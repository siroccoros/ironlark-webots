#ifndef WB_FAST_IMAGE_DECODER_HPP
#define WB_FAST_IMAGE_DECODER_HPP

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <QtCore/QString>

class WbGroup;
class WbImageTexture;
class WbNode;

namespace WbDxtCompressor {
  void compressWithMipmaps(const uint8_t *rgba, int width, int height, bool hasAlpha, std::vector<uint8_t> &outData,
                           std::vector<int> &outOffsets, std::vector<int> &outSizes);
  void compressNormalBc5WithMipmaps(const uint8_t *rgba, int width, int height, std::vector<uint8_t> &outData,
                                    std::vector<int> &outOffsets, std::vector<int> &outSizes);
}  // namespace WbDxtCompressor

struct WbDecodedImage {
  int width = 0;
  int height = 0;
  int channels = 4;  // 1=R8 (grayscale/single-channel), 3=BGR8, 4=BGRA8
  bool hasAlpha = false;
  bool isCompressed = false;
  bool isBc3 = false;  // BC3 RGBA
  bool isBc5 = false;  // BC5 RG (hardware tangent-space normal map)
  uint8_t mode = 0;    // 0=color, 1=normal, 2=single-channel (roughness/metalness/occlusion)
  bool ok = false;
  std::vector<uint8_t> pixels;
  std::vector<uint8_t> compressedData;
  std::vector<int> mipOffsets;
  std::vector<int> mipSizes;
};

namespace WbFastImageDecoder {

  uint8_t detectTextureMode(const WbImageTexture *tex, const QString &completeUrl);
  bool decodeFile(const std::string &filePath, int quality, uint8_t mode, WbDecodedImage &out);

  class PreloadPool {
  public:
    static constexpr size_t MAX_READY_BYTES = 192ULL * 1024 * 1024;
    static constexpr size_t MAX_IN_FLIGHT = 64;

    static PreloadPool &instance();
    bool isActive() const { return mActive.load(std::memory_order_acquire); }
    void beginAsync();
    void enqueue(const std::string &diskPath, uint8_t mode);
    void enqueueTextureNode(WbImageTexture *tex);
    void enqueueSubtree(WbNode *node);
    void start(WbGroup *root);
    bool take(const std::string &diskPath, uint8_t expectedMode, WbDecodedImage &out);
    void finish();

  private:
    enum Status : uint8_t {
      STATUS_QUEUED = 0,
      STATUS_DECODING = 1,
      STATUS_READY = 2,
      STATUS_CONSUMED = 3,
    };
    struct EntryState {
      Status status;
      uint8_t mode;
    };
    void workerLoop();

    int mQuality = 4;
    std::vector<std::pair<std::string, uint8_t>> mFiles;
    size_t mNextIdx = 0;
    bool mNoMoreWork = false;
    std::atomic<bool> mActive{false};
    std::atomic<bool> mStop{true};
    std::vector<std::thread> mWorkers;
    std::mutex mMutex;
    std::condition_variable mCvReady;
    std::condition_variable mCvWork;
    size_t mInFlight = 0;
    size_t mReadyBytes = 0;
    std::unordered_map<std::string, EntryState> mState;
    std::unordered_map<std::string, WbDecodedImage> mReady;
    std::unordered_set<std::string> mSeenUrlKeys;
  };

}  // namespace WbFastImageDecoder

#endif  // WB_FAST_IMAGE_DECODER_HPP

#if defined(WB_FAST_IMAGE_DECODER_IMPL) && !defined(WB_FAST_IMAGE_DECODER_IMPL_DONE)
#define WB_FAST_IMAGE_DECODER_IMPL_DONE

#include <algorithm>
#include <csetjmp>
#include <cstdio>
#include <cstring>

#include <png.h>
#include <jpeglib.h>

#include "WbBaseNode.hpp"
#include "WbField.hpp"
#include "WbGroup.hpp"
#include "WbImageTexture.hpp"
#include "WbMFString.hpp"
#include "WbMathsUtilities.hpp"
#include "WbNetwork.hpp"
#include "WbPreferences.hpp"
#include "WbProtoModel.hpp"
#include "WbUrl.hpp"

namespace WbFastImageDecoder {

  struct JpegErrMgr {
    struct jpeg_error_mgr pub;
    jmp_buf setjmp_buffer;
  };

  static inline void jpegErrExit(j_common_ptr cinfo) {
    JpegErrMgr *myerr = reinterpret_cast<JpegErrMgr *>(cinfo->err);
    longjmp(myerr->setjmp_buffer, 1);
  }

  static inline bool useCpuDxt() {
    static const bool enabled = (std::getenv("IRONLARK_CPU_DXT") && std::getenv("IRONLARK_CPU_DXT")[0] == '1');
    return enabled;
  }

  static inline bool isPowerOfTwo(int v) {
    return v > 0 && (v & (v - 1)) == 0;
  }

  uint8_t detectTextureMode(const WbImageTexture *tex, const QString &completeUrl) {
    if (tex) {
      for (int pass = 0; pass < 2; ++pass) {
        if (const WbField *pf = tex->parentField(pass == 0)) {
          const QString &n = pf->name();
          if (n == "normalMap")
            return 1;
          if (n == "roughnessMap" || n == "metalnessMap" || n == "occlusionMap")
            return 2;
        }
      }
    }
    if (completeUrl.contains("normal", Qt::CaseInsensitive))
      return 1;
    if (completeUrl.contains("roughness", Qt::CaseInsensitive) || completeUrl.contains("metalness", Qt::CaseInsensitive) ||
        completeUrl.contains("occlusion", Qt::CaseInsensitive))
      return 2;
    return 0;
  }

  static inline void computeTargetSize(int srcW, int srcH, int quality, int &dstW, int &dstH) {
    dstW = WbMathsUtilities::nextPowerOf2(srcW);
    dstH = WbMathsUtilities::nextPowerOf2(srcH);
    const int multiplier = quality / 2;
    const int divider = (multiplier == 0) ? 4 : (multiplier == 1 ? 2 : 1);
    const int maxRes = 1 << (9 + multiplier);  // 512, 1024, 2048
    if (divider != 1) {
      if (dstW >= maxRes)
        dstW /= divider;
      if (dstH >= maxRes)
        dstH /= divider;
    }
  }

  static inline void downsampleBox2x(const uint8_t *src, int sw, int sh, int ch, std::vector<uint8_t> &dst, int &dw, int &dh) {
    dw = sw >> 1;
    dh = sh >> 1;
    dst.resize(static_cast<size_t>(dw) * dh * ch);
    uint8_t *out = dst.data();
    const size_t stride = static_cast<size_t>(sw) * ch;
    for (int y = 0; y < dh; ++y) {
      const uint8_t *r0 = src + static_cast<size_t>(2 * y) * stride;
      const uint8_t *r1 = r0 + stride;
      uint8_t *o = out + static_cast<size_t>(y) * dw * ch;
      for (int x = 0; x < dw; ++x) {
        const size_t i0 = static_cast<size_t>(2 * x) * ch;
        const size_t i1 = i0 + ch;
        for (int c = 0; c < ch; ++c)
          o[x * ch + c] = static_cast<uint8_t>((r0[i0 + c] + r0[i1 + c] + r1[i0 + c] + r1[i1 + c] + 2) >> 2);
      }
    }
  }

  static inline bool decodePng(FILE *fp, int quality, uint8_t mode, WbDecodedImage &out) {
    const bool isNormal = (mode == 1);
    const bool isSingle = (mode == 2);
    png_structp png = png_create_read_struct(PNG_LIBPNG_VER_STRING, NULL, NULL, NULL);
    if (!png)
      return false;
    png_infop info = png_create_info_struct(png);
    if (!info) {
      png_destroy_read_struct(&png, NULL, NULL);
      return false;
    }
    if (setjmp(png_jmpbuf(png))) {
      png_destroy_read_struct(&png, &info, NULL);
      return false;
    }
    png_init_io(png, fp);
    png_read_info(png, info);

    const int w = static_cast<int>(png_get_image_width(png, info));
    const int h = static_cast<int>(png_get_image_height(png, info));
    const png_byte color_type = png_get_color_type(png, info);
    const png_byte bit_depth = png_get_bit_depth(png, info);

    if (w <= 0 || h <= 0 || !isPowerOfTwo(w) || !isPowerOfTwo(h)) {
      png_destroy_read_struct(&png, &info, NULL);
      return false;
    }

    int dstW = w, dstH = h;
    computeTargetSize(w, h, quality, dstW, dstH);
    const bool doCompress = useCpuDxt() && dstW >= 16 && dstH >= 16;
    const bool hasAlpha = (!isNormal && !isSingle) &&
                          (((color_type & PNG_COLOR_MASK_ALPHA) != 0) || (png_get_valid(png, info, PNG_INFO_tRNS) != 0));
    const bool nativeGray = !hasAlpha && color_type == PNG_COLOR_TYPE_GRAY;
    const bool wantR8 = !doCompress && (isSingle || nativeGray);

    if (bit_depth == 16)
      png_set_strip_16(png);
    if (color_type == PNG_COLOR_TYPE_PALETTE)
      png_set_palette_to_rgb(png);
    if (color_type == PNG_COLOR_TYPE_GRAY && bit_depth < 8)
      png_set_expand_gray_1_2_4_to_8(png);

    int ch = 4;
    bool extractRed = false;
    if (wantR8) {
      if (color_type == PNG_COLOR_TYPE_GRAY) {
        ch = 1;
      } else if (color_type == PNG_COLOR_TYPE_GRAY_ALPHA) {
        png_set_strip_alpha(png);
        ch = 1;
      } else {
        // RGB/RGBA/Palette PNG used as single-channel roughness/metalness/occlusion map: extract exact .r byte.
        if (png_get_valid(png, info, PNG_INFO_tRNS))
          png_set_tRNS_to_alpha(png);
        if ((color_type & PNG_COLOR_MASK_ALPHA) != 0 || png_get_valid(png, info, PNG_INFO_tRNS))
          png_set_strip_alpha(png);
        ch = 3;
        extractRed = true;
      }
    } else {
      if (png_get_valid(png, info, PNG_INFO_tRNS))
        png_set_tRNS_to_alpha(png);
      if (color_type == PNG_COLOR_TYPE_GRAY || color_type == PNG_COLOR_TYPE_GRAY_ALPHA)
        png_set_gray_to_rgb(png);
      if (((color_type & PNG_COLOR_MASK_ALPHA) == 0) && (png_get_valid(png, info, PNG_INFO_tRNS) == 0))
        png_set_filler(png, 0xFF, PNG_FILLER_AFTER);
      if (!doCompress)
        png_set_bgr(png);
      ch = 4;
    }

    png_read_update_info(png, info);

    std::vector<uint8_t> buf(static_cast<size_t>(w) * h * ch);
    std::vector<png_bytep> rows(h);
    for (int y = 0; y < h; ++y)
      rows[y] = buf.data() + static_cast<size_t>(y) * w * ch;

    png_read_image(png, rows.data());
    png_read_end(png, NULL);
    png_destroy_read_struct(&png, &info, NULL);

    if (extractRed) {
      const size_t nPix = static_cast<size_t>(w) * h;
      std::vector<uint8_t> rbuf(nPix);
      const uint8_t *src = buf.data();
      uint8_t *dst = rbuf.data();
      for (size_t i = 0; i < nPix; ++i)
        dst[i] = src[i * 3];
      buf.swap(rbuf);
      ch = 1;
    }

    int curW = w, curH = h;
    while (curW > dstW && curH > dstH && (curW & 1) == 0 && (curH & 1) == 0) {
      std::vector<uint8_t> half;
      downsampleBox2x(buf.data(), curW, curH, ch, half, curW, curH);
      buf.swap(half);
    }
    if (curW != dstW || curH != dstH)
      return false;

    out.width = curW;
    out.height = curH;
    out.hasAlpha = hasAlpha;
    out.mode = mode;
    if (doCompress) {
      if (isNormal) {
        WbDxtCompressor::compressNormalBc5WithMipmaps(buf.data(), curW, curH, out.compressedData, out.mipOffsets, out.mipSizes);
        out.isBc5 = true;
        out.isBc3 = false;
        out.channels = 2;
      } else {
        WbDxtCompressor::compressWithMipmaps(buf.data(), curW, curH, hasAlpha, out.compressedData, out.mipOffsets,
                                             out.mipSizes);
        out.isBc5 = false;
        out.isBc3 = hasAlpha;
        out.channels = hasAlpha ? 4 : 3;
      }
      out.isCompressed = true;
    } else {
      out.isCompressed = false;
      out.isBc3 = false;
      out.isBc5 = false;
      out.channels = ch;
      out.pixels.swap(buf);
    }
    out.ok = true;
    return true;
  }

  static inline bool decodeJpeg(FILE *fp, int quality, uint8_t mode, WbDecodedImage &out) {
    const bool isNormal = (mode == 1);
    const bool isSingle = (mode == 2);
    struct jpeg_decompress_struct cinfo;
    JpegErrMgr jerr;
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = jpegErrExit;
    if (setjmp(jerr.setjmp_buffer)) {
      jpeg_destroy_decompress(&cinfo);
      return false;
    }
    jpeg_create_decompress(&cinfo);
    jpeg_stdio_src(&cinfo, fp);
    if (jpeg_read_header(&cinfo, TRUE) != JPEG_HEADER_OK) {
      jpeg_destroy_decompress(&cinfo);
      return false;
    }

    const int srcW = static_cast<int>(cinfo.image_width);
    const int srcH = static_cast<int>(cinfo.image_height);
    if (srcW <= 0 || srcH <= 0 || !isPowerOfTwo(srcW) || !isPowerOfTwo(srcH)) {
      jpeg_destroy_decompress(&cinfo);
      return false;
    }

    int dstW = srcW, dstH = srcH;
    computeTargetSize(srcW, srcH, quality, dstW, dstH);
    const bool doCompress = useCpuDxt() && dstW >= 16 && dstH >= 16;
    const bool wantR8 = !doCompress && (isSingle || cinfo.jpeg_color_space == JCS_GRAYSCALE);

    if (srcW / dstW == 4 && srcH / dstH == 4) {
      cinfo.scale_num = 1;
      cinfo.scale_denom = 4;
    } else if (srcW / dstW == 2 && srcH / dstH == 2) {
      cinfo.scale_num = 1;
      cinfo.scale_denom = 2;
    }

    int ch = 4;
    if (wantR8) {
      cinfo.out_color_space = JCS_GRAYSCALE;
      ch = 1;
    } else if (doCompress) {
#ifdef JCS_EXTENSIONS
      cinfo.out_color_space = JCS_EXT_RGBA;
      ch = 4;
#else
      cinfo.out_color_space = JCS_RGB;
      ch = 3;
#endif
    } else {
#ifdef JCS_EXTENSIONS
      // Native 4-byte GPU DMA format: zero CPU BGR swap, zero NVIDIA 3->4 byte re-pack!
      cinfo.out_color_space = JCS_EXT_BGRA;
      ch = 4;
#else
      cinfo.out_color_space = JCS_RGB;
      ch = 3;
#endif
    }

    jpeg_start_decompress(&cinfo);
    const int w = static_cast<int>(cinfo.output_width);
    const int h = static_cast<int>(cinfo.output_height);
    if (w != dstW || h != dstH) {
      jpeg_finish_decompress(&cinfo);
      jpeg_destroy_decompress(&cinfo);
      return false;
    }

    std::vector<uint8_t> buf(static_cast<size_t>(w) * h * ch);
    JSAMPROW rowPtrs[16];
    while (cinfo.output_scanline < cinfo.output_height) {
      const int rem = static_cast<int>(cinfo.output_height - cinfo.output_scanline);
      const int batch = rem < 16 ? rem : 16;
      for (int k = 0; k < batch; ++k)
        rowPtrs[k] = buf.data() + static_cast<size_t>(cinfo.output_scanline + k) * w * ch;
      jpeg_read_scanlines(&cinfo, rowPtrs, batch);
    }
    jpeg_finish_decompress(&cinfo);
    jpeg_destroy_decompress(&cinfo);

    out.width = w;
    out.height = h;
    out.hasAlpha = false;
    out.mode = mode;
    if (doCompress) {
#ifndef JCS_EXTENSIONS
      std::vector<uint8_t> rgba(static_cast<size_t>(w) * h * 4);
      for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i) {
        rgba[4 * i] = buf[3 * i];
        rgba[4 * i + 1] = buf[3 * i + 1];
        rgba[4 * i + 2] = buf[3 * i + 2];
        rgba[4 * i + 3] = 255;
      }
      buf.swap(rgba);
#endif
      if (isNormal) {
        WbDxtCompressor::compressNormalBc5WithMipmaps(buf.data(), w, h, out.compressedData, out.mipOffsets, out.mipSizes);
        out.isBc5 = true;
        out.isBc3 = false;
        out.channels = 2;
      } else {
        WbDxtCompressor::compressWithMipmaps(buf.data(), w, h, false, out.compressedData, out.mipOffsets, out.mipSizes);
        out.isBc5 = false;
        out.isBc3 = false;
        out.channels = 3;
      }
      out.isCompressed = true;
    } else {
#ifndef JCS_EXTENSIONS
      if (ch == 3) {
        for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i)
          std::swap(buf[3 * i], buf[3 * i + 2]);
      }
#endif
      out.isCompressed = false;
      out.isBc3 = false;
      out.isBc5 = false;
      out.channels = ch;
      out.pixels.swap(buf);
    }
    out.ok = true;
    return true;
  }

  bool decodeFile(const std::string &filePath, int quality, uint8_t mode, WbDecodedImage &out) {
    FILE *fp = std::fopen(filePath.c_str(), "rb");
    if (!fp)
      return false;
    uint8_t sig[8] = {0};
    const size_t n = std::fread(sig, 1, 8, fp);
    std::rewind(fp);
    bool ok = false;
    if (n >= 8 && png_sig_cmp(sig, 0, 8) == 0)
      ok = decodePng(fp, quality, mode, out);
    else if (n >= 2 && sig[0] == 0xFF && sig[1] == 0xD8)
      ok = decodeJpeg(fp, quality, mode, out);
    std::fclose(fp);
    return ok;
  }

  PreloadPool &PreloadPool::instance() {
    static PreloadPool p;
    return p;
  }

  void PreloadPool::beginAsync() {
    finish();
    mQuality = WbPreferences::instance()->value("OpenGL/textureQuality", 4).toInt();
    mFiles.clear();
    mState.clear();
    mReady.clear();
    mSeenUrlKeys.clear();
    mNextIdx = 0;
    mInFlight = 0;
    mReadyBytes = 0;
    mNoMoreWork = false;
    mStop.store(false, std::memory_order_relaxed);
    mActive.store(true, std::memory_order_release);

    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const unsigned nThreads = hw > 1 ? hw - 1 : 1;
    mWorkers.reserve(nThreads);
    for (unsigned t = 0; t < nThreads; ++t)
      mWorkers.emplace_back([this]() { workerLoop(); });
  }

  void PreloadPool::enqueue(const std::string &diskPath, uint8_t mode) {
    if (!mActive.load(std::memory_order_acquire) || diskPath.empty())
      return;
    {
      std::lock_guard<std::mutex> lk(mMutex);
      auto it = mState.find(diskPath);
      if (it != mState.end())
        return;
      mState[diskPath] = {STATUS_QUEUED, mode};
      mFiles.emplace_back(diskPath, mode);
    }
    mCvWork.notify_one();
  }

  void PreloadPool::enqueueTextureNode(WbImageTexture *tex) {
    if (!tex || !mActive.load(std::memory_order_acquire))
      return;
    const WbMFString *url = tex->findMFString("url");
    if (!url || url->size() == 0)
      return;
    const QString raw = url->item(0);
    if (raw.isEmpty())
      return;
    const WbNode *protoNode = tex->containingProto(false);
    const QString scope = (protoNode && protoNode->proto()) ? protoNode->proto()->url() : QString();
    std::string rawKey;
    rawKey.reserve(scope.size() + 1 + raw.size());
    rawKey.append(scope.toUtf8().constData());
    rawKey.push_back('|');
    rawKey.append(raw.toUtf8().constData());
    {
      std::lock_guard<std::mutex> lk(mMutex);
      if (!mSeenUrlKeys.insert(std::move(rawKey)).second)
        return;
    }

    const QString completeUrl = WbUrl::computePath(tex, "url", raw, false);
    if (completeUrl.isEmpty() || completeUrl == WbUrl::missingTexture())
      return;
    QString diskPath;
    if (WbUrl::isWeb(completeUrl)) {
      if (!WbNetwork::instance()->isCachedWithMapUpdate(completeUrl))
        return;
      diskPath = WbNetwork::instance()->get(completeUrl);
    } else
      diskPath = completeUrl;
    const std::string key = diskPath.toStdString();
    if (key.empty())
      return;
    enqueue(key, detectTextureMode(tex, completeUrl));
  }

  void PreloadPool::enqueueSubtree(WbNode *node) {
    if (!node || !mActive.load(std::memory_order_acquire))
      return;
    if (WbImageTexture *tex = dynamic_cast<WbImageTexture *>(node))
      enqueueTextureNode(tex);
    const QList<WbNode *> subs = node->subNodes(true, true, false);
    for (int i = 0; i < subs.size(); ++i) {
      if (WbImageTexture *tex = dynamic_cast<WbImageTexture *>(subs[i]))
        enqueueTextureNode(tex);
    }
  }

  void PreloadPool::start(WbGroup *root) {
    if (!root)
      return;
    if (!mActive.load(std::memory_order_acquire))
      beginAsync();

    const QList<WbNode *> nodes = root->subNodes(true, true, false);
    for (int i = 0; i < nodes.size(); ++i) {
      WbImageTexture *tex = dynamic_cast<WbImageTexture *>(nodes[i]);
      if (tex)
        enqueueTextureNode(tex);
    }
    {
      std::lock_guard<std::mutex> lk(mMutex);
      mNoMoreWork = true;
    }
    mCvWork.notify_all();
  }

  bool PreloadPool::take(const std::string &diskPath, uint8_t expectedMode, WbDecodedImage &out) {
    std::unique_lock<std::mutex> lk(mMutex);
    auto st = mState.find(diskPath);
    if (st == mState.end())
      return false;
    if (st->second.status == STATUS_QUEUED) {
      st->second.status = STATUS_CONSUMED;
      lk.unlock();
      return decodeFile(diskPath, mQuality, expectedMode, out);
    }
    while (st->second.status == STATUS_DECODING && !mStop.load(std::memory_order_relaxed))
      mCvReady.wait(lk);
    if (st->second.status == STATUS_READY) {
      auto it = mReady.find(diskPath);
      st->second.status = STATUS_CONSUMED;
      if (it != mReady.end()) {
        const size_t sz = it->second.pixels.size() + it->second.compressedData.size();
        out = std::move(it->second);
        mReady.erase(it);
        mReadyBytes = (mReadyBytes >= sz) ? (mReadyBytes - sz) : 0;
        mCvWork.notify_one();
        if (out.ok && out.mode == expectedMode)
          return true;
        lk.unlock();
        return decodeFile(diskPath, mQuality, expectedMode, out);
      }
    }
    return false;
  }

  void PreloadPool::finish() {
    mActive.store(false, std::memory_order_release);
    {
      std::lock_guard<std::mutex> lk(mMutex);
      mStop.store(true, std::memory_order_relaxed);
      mNoMoreWork = true;
    }
    mCvWork.notify_all();
    mCvReady.notify_all();
    for (auto &w : mWorkers) {
      if (w.joinable())
        w.join();
    }
    mWorkers.clear();
    {
      std::lock_guard<std::mutex> lk(mMutex);
      mReady.clear();
      mState.clear();
      mFiles.clear();
      mSeenUrlKeys.clear();
      mInFlight = 0;
      mReadyBytes = 0;
      mNextIdx = 0;
    }
  }

  void PreloadPool::workerLoop() {
    while (true) {
      std::string path;
      uint8_t mode = 0;
      {
        std::unique_lock<std::mutex> lk(mMutex);
        mCvWork.wait(lk, [this]() {
          if (mStop.load(std::memory_order_relaxed))
            return true;
          if (mNextIdx < mFiles.size() && (mInFlight < 4 || (mInFlight < MAX_IN_FLIGHT && mReadyBytes < MAX_READY_BYTES)))
            return true;
          return mNoMoreWork && mNextIdx >= mFiles.size();
        });
        if (mStop.load(std::memory_order_relaxed))
          break;
        while (mNextIdx < mFiles.size()) {
          const size_t idx = mNextIdx++;
          auto st = mState.find(mFiles[idx].first);
          if (st != mState.end() && st->second.status == STATUS_QUEUED) {
            st->second.status = STATUS_DECODING;
            ++mInFlight;
            path = mFiles[idx].first;
            mode = st->second.mode;
            break;
          }
        }
        if (path.empty()) {
          if (mNoMoreWork)
            break;
          continue;
        }
      }
      WbDecodedImage img;
      const bool ok = decodeFile(path, mQuality, mode, img);
      {
        std::lock_guard<std::mutex> lk(mMutex);
        if (mInFlight > 0)
          --mInFlight;
        auto st = mState.find(path);
        if (st != mState.end() && st->second.status == STATUS_DECODING) {
          if (ok) {
            mReadyBytes += img.pixels.size() + img.compressedData.size();
            mReady.emplace(path, std::move(img));
            st->second.status = STATUS_READY;
          } else {
            st->second.status = STATUS_CONSUMED;
          }
        }
        mCvWork.notify_one();
      }
      mCvReady.notify_all();
    }
  }

}  // namespace WbFastImageDecoder

#endif  // WB_FAST_IMAGE_DECODER_IMPL
