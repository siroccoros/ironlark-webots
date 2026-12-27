#ifndef WB_FAST_IMAGE_DECODER_HPP
#define WB_FAST_IMAGE_DECODER_HPP

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#ifndef WB_FAST_IMAGE_DECODER_CORE_ONLY
#include <QtCore/QString>
#endif

class WbGroup;
class WbImageTexture;
class WbNode;

struct WbFreeDeleter {
  void operator()(uint8_t *p) const noexcept { std::free(p); }
};

struct WbDecodedImage {
  int width = 0;
  int height = 0;
  int channels = 4;  // 1=R8 (grayscale/single-channel), 3=BGR8, 4=BGRA8
  bool hasAlpha = false;
  uint8_t mode = 0;  // 0=color, 1=normal, 2=single-channel (roughness/metalness/occlusion)
  bool ok = false;
  std::unique_ptr<uint8_t[], WbFreeDeleter> pixels;
  size_t pixelBytes = 0;
};

namespace WbFastImageDecoder {

#ifndef WB_FAST_IMAGE_DECODER_CORE_ONLY
  uint8_t detectTextureMode(const WbImageTexture *tex);
#endif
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
    struct WorkItem {
      std::string path;
      std::string key;
      uint8_t mode;
    };
    void workerLoop();

    int mQuality = 4;
    std::vector<WorkItem> mFiles;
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
    std::unordered_map<std::string, Status> mState;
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
#include <cstdlib>
#include <cstring>

#include <png.h>
#include <jpeglib.h>

#ifndef WB_FAST_IMAGE_DECODER_CORE_ONLY
#include "WbBaseNode.hpp"
#include "WbField.hpp"
#include "WbGroup.hpp"
#include "WbImageTexture.hpp"
#include "WbMFString.hpp"
#include "WbNetwork.hpp"
#include "WbPreferences.hpp"
#include "WbProtoModel.hpp"
#include "WbUrl.hpp"
#endif

namespace WbFastImageDecoder {

  struct JpegErrMgr {
    struct jpeg_error_mgr pub;
    jmp_buf setjmp_buffer;
  };

  static inline void jpegErrExit(j_common_ptr cinfo) {
    JpegErrMgr *myerr = reinterpret_cast<JpegErrMgr *>(cinfo->err);
    longjmp(myerr->setjmp_buffer, 1);
  }

  static inline bool isPowerOfTwo(int v) {
    return v > 0 && (v & (v - 1)) == 0;
  }

#ifndef WB_FAST_IMAGE_DECODER_CORE_ONLY
  uint8_t detectTextureMode(const WbImageTexture *tex) {
    for (int pass = 0; tex && pass < 2; ++pass) {
      const WbField *pf = tex->parentField(pass == 0);
      if (!pf)
        continue;
      const QString &n = pf->name();
      if (n == "normalMap")
        return 1;
      if (n == "roughnessMap" || n == "metalnessMap" || n == "occlusionMap")
        return 2;
      if (n == "baseColorMap" || n == "emissiveColorMap" || n == "texture")
        return 0;
    }
    return 0;
  }
#endif

  static inline void computeTargetSize(int srcW, int srcH, int quality, int &dstW, int &dstH) {
    // Callers validate isPowerOfTwo(srcW) && isPowerOfTwo(srcH) before calling.
    dstW = srcW;
    dstH = srcH;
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

  static inline bool downsampleBox2x(const uint8_t *src, int sw, int sh, int ch,
                                     std::unique_ptr<uint8_t[], WbFreeDeleter> &dst, size_t &dstBytes, int &dw, int &dh) {
    dw = sw >> 1;
    dh = sh >> 1;
    dstBytes = static_cast<size_t>(dw) * dh * ch;
    uint8_t *out = static_cast<uint8_t *>(std::malloc(dstBytes));
    if (!out)
      return false;
    dst.reset(out);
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
    return true;
  }

  struct PngDecodeState {
    png_structp png = NULL;
    png_infop info = NULL;
    uint8_t *rawBuf = NULL;
    png_bytep *rows = NULL;
    int w = 0;
    int h = 0;
    int dstW = 0;
    int dstH = 0;
    int ch = 4;
    bool hasAlpha = false;
    bool extractRed = false;
  };

  // Pure C-lifetime setjmp wrapper (noinline): zero local C++ objects with destructors across longjmp.
  static __attribute__((noinline)) bool decodePngRaw(FILE *fp, int quality, uint8_t mode, PngDecodeState *st) {
    const bool isNormal = (mode == 1);
    const bool isSingle = (mode == 2);
    st->png = png_create_read_struct(PNG_LIBPNG_VER_STRING, NULL, NULL, NULL);
    if (!st->png)
      return false;
    st->info = png_create_info_struct(st->png);
    if (!st->info)
      return false;
    if (setjmp(png_jmpbuf(st->png)))
      return false;

    png_init_io(st->png, fp);
    png_read_info(st->png, st->info);

    const int w = static_cast<int>(png_get_image_width(st->png, st->info));
    const int h = static_cast<int>(png_get_image_height(st->png, st->info));
    const png_byte color_type = png_get_color_type(st->png, st->info);
    const png_byte bit_depth = png_get_bit_depth(st->png, st->info);

    if (w <= 0 || h <= 0 || w > 16384 || h > 16384 || !isPowerOfTwo(w) || !isPowerOfTwo(h))
      return false;

    int dstW = w, dstH = h;
    computeTargetSize(w, h, quality, dstW, dstH);
    const bool hasAlpha = (!isNormal && !isSingle) &&
                          (((color_type & PNG_COLOR_MASK_ALPHA) != 0) || (png_get_valid(st->png, st->info, PNG_INFO_tRNS) != 0));
    const bool nativeGray = !hasAlpha && color_type == PNG_COLOR_TYPE_GRAY;
    const bool wantR8 = isSingle || nativeGray;

    if (bit_depth == 16)
      png_set_strip_16(st->png);
    if (color_type == PNG_COLOR_TYPE_PALETTE)
      png_set_palette_to_rgb(st->png);
    if (color_type == PNG_COLOR_TYPE_GRAY && bit_depth < 8)
      png_set_expand_gray_1_2_4_to_8(st->png);

    int ch = 4;
    bool extractRed = false;
    if (wantR8) {
      if (color_type == PNG_COLOR_TYPE_GRAY) {
        ch = 1;
      } else if (color_type == PNG_COLOR_TYPE_GRAY_ALPHA) {
        png_set_strip_alpha(st->png);
        ch = 1;
      } else {
        // RGB/RGBA/Palette PNG used as single-channel roughness/metalness/occlusion map: extract exact .r byte.
        if (png_get_valid(st->png, st->info, PNG_INFO_tRNS))
          png_set_tRNS_to_alpha(st->png);
        if ((color_type & PNG_COLOR_MASK_ALPHA) != 0 || png_get_valid(st->png, st->info, PNG_INFO_tRNS))
          png_set_strip_alpha(st->png);
        ch = 3;
        extractRed = true;
      }
    } else {
      if (png_get_valid(st->png, st->info, PNG_INFO_tRNS))
        png_set_tRNS_to_alpha(st->png);
      if (color_type == PNG_COLOR_TYPE_GRAY || color_type == PNG_COLOR_TYPE_GRAY_ALPHA)
        png_set_gray_to_rgb(st->png);
      if (((color_type & PNG_COLOR_MASK_ALPHA) == 0) && (png_get_valid(st->png, st->info, PNG_INFO_tRNS) == 0))
        png_set_filler(st->png, 0xFF, PNG_FILLER_AFTER);
      png_set_bgr(st->png);
      ch = 4;
    }

    png_read_update_info(st->png, st->info);

    st->w = w;
    st->h = h;
    st->dstW = dstW;
    st->dstH = dstH;
    st->ch = ch;
    st->hasAlpha = hasAlpha;
    st->extractRed = extractRed;

    const size_t stride = static_cast<size_t>(w) * ch;
    st->rawBuf = static_cast<uint8_t *>(std::malloc(stride * h));
    st->rows = static_cast<png_bytep *>(std::malloc(static_cast<size_t>(h) * sizeof(png_bytep)));
    if (!st->rawBuf || !st->rows)
      return false;
    for (int y = 0; y < h; ++y)
      st->rows[y] = st->rawBuf + static_cast<size_t>(y) * stride;

    png_read_image(st->png, st->rows);
    png_read_end(st->png, NULL);
    return true;
  }

  static inline bool decodePng(FILE *fp, int quality, uint8_t mode, WbDecodedImage &out) {
    PngDecodeState st;
    const bool ok = decodePngRaw(fp, quality, mode, &st);
    if (st.png)
      png_destroy_read_struct(&st.png, st.info ? &st.info : NULL, NULL);
    std::free(st.rows);
    st.rows = NULL;
    if (!ok) {
      std::free(st.rawBuf);
      return false;
    }

    int ch = st.ch;
    std::unique_ptr<uint8_t[], WbFreeDeleter> buf(st.rawBuf);
    st.rawBuf = NULL;
    size_t bufBytes = static_cast<size_t>(st.w) * st.h * ch;
    if (st.extractRed) {
      const size_t nPix = static_cast<size_t>(st.w) * st.h;
      uint8_t *red = static_cast<uint8_t *>(std::malloc(nPix));
      if (!red)
        return false;
      const uint8_t *src = buf.get();
      for (size_t i = 0; i < nPix; ++i)
        red[i] = src[i * 3];
      buf.reset(red);
      bufBytes = nPix;
      ch = 1;
    }

    int curW = st.w, curH = st.h;
    while (curW > st.dstW && curH > st.dstH && (curW & 1) == 0 && (curH & 1) == 0) {
      std::unique_ptr<uint8_t[], WbFreeDeleter> half;
      size_t halfBytes = 0;
      if (!downsampleBox2x(buf.get(), curW, curH, ch, half, halfBytes, curW, curH))
        return false;
      buf = std::move(half);
      bufBytes = halfBytes;
    }
    if (curW != st.dstW || curH != st.dstH)
      return false;

    out.width = curW;
    out.height = curH;
    out.hasAlpha = st.hasAlpha;
    out.mode = mode;
    out.channels = ch;
    out.pixels = std::move(buf);
    out.pixelBytes = bufBytes;
    out.ok = true;
    return true;
  }

  struct JpegDecodeState {
    struct jpeg_decompress_struct cinfo;
    JpegErrMgr jerr;
    bool created = false;
    uint8_t *rawBuf = NULL;
    int w = 0;
    int h = 0;
    int ch = 4;
  };

  // Pure C-lifetime setjmp wrapper (noinline): zero local C++ objects with destructors across longjmp.
  static __attribute__((noinline)) bool decodeJpegRaw(FILE *fp, int quality, uint8_t mode, JpegDecodeState *st) {
    const bool isSingle = (mode == 2);
    st->cinfo.err = jpeg_std_error(&st->jerr.pub);
    st->jerr.pub.error_exit = jpegErrExit;
    if (setjmp(st->jerr.setjmp_buffer))
      return false;

    jpeg_create_decompress(&st->cinfo);
    st->created = true;
    jpeg_stdio_src(&st->cinfo, fp);
    if (jpeg_read_header(&st->cinfo, TRUE) != JPEG_HEADER_OK)
      return false;

    const int srcW = static_cast<int>(st->cinfo.image_width);
    const int srcH = static_cast<int>(st->cinfo.image_height);
    if (srcW <= 0 || srcH <= 0 || srcW > 16384 || srcH > 16384 || !isPowerOfTwo(srcW) || !isPowerOfTwo(srcH))
      return false;

    int dstW = srcW, dstH = srcH;
    computeTargetSize(srcW, srcH, quality, dstW, dstH);
    const bool wantR8 = isSingle || st->cinfo.jpeg_color_space == JCS_GRAYSCALE;

    if (srcW / dstW == 4 && srcH / dstH == 4) {
      st->cinfo.scale_num = 1;
      st->cinfo.scale_denom = 4;
    } else if (srcW / dstW == 2 && srcH / dstH == 2) {
      st->cinfo.scale_num = 1;
      st->cinfo.scale_denom = 2;
    }

    int ch = 4;
    if (wantR8) {
      st->cinfo.out_color_space = JCS_GRAYSCALE;
      ch = 1;
    } else {
#ifdef JCS_EXTENSIONS
      // Native 4-byte GPU DMA format: zero CPU BGR swap, zero NVIDIA 3->4 byte re-pack!
      st->cinfo.out_color_space = JCS_EXT_BGRA;
      ch = 4;
#else
      st->cinfo.out_color_space = JCS_RGB;
      ch = 3;
#endif
    }

    jpeg_start_decompress(&st->cinfo);
    const int w = static_cast<int>(st->cinfo.output_width);
    const int h = static_cast<int>(st->cinfo.output_height);
    if (w != dstW || h != dstH)
      return false;

    st->w = w;
    st->h = h;
    st->ch = ch;
    const size_t stride = static_cast<size_t>(w) * ch;
    st->rawBuf = static_cast<uint8_t *>(std::malloc(stride * h));
    if (!st->rawBuf)
      return false;

    JSAMPROW rowPtrs[16];
    while (st->cinfo.output_scanline < st->cinfo.output_height) {
      const int rem = static_cast<int>(st->cinfo.output_height - st->cinfo.output_scanline);
      const int batch = rem < 16 ? rem : 16;
      for (int k = 0; k < batch; ++k)
        rowPtrs[k] = st->rawBuf + static_cast<size_t>(st->cinfo.output_scanline + k) * stride;
      jpeg_read_scanlines(&st->cinfo, rowPtrs, batch);
    }
    jpeg_finish_decompress(&st->cinfo);
    return true;
  }

  static inline bool decodeJpeg(FILE *fp, int quality, uint8_t mode, WbDecodedImage &out) {
    JpegDecodeState st;
    const bool ok = decodeJpegRaw(fp, quality, mode, &st);
    if (st.created)
      jpeg_destroy_decompress(&st.cinfo);
    if (!ok) {
      std::free(st.rawBuf);
      return false;
    }

    const size_t bytes = static_cast<size_t>(st.w) * st.h * st.ch;
    std::unique_ptr<uint8_t[], WbFreeDeleter> buf(st.rawBuf);
    st.rawBuf = NULL;

    out.width = st.w;
    out.height = st.h;
    out.hasAlpha = false;
    out.mode = mode;
#ifndef JCS_EXTENSIONS
    if (st.ch == 3) {
      uint8_t *p = buf.get();
      for (size_t i = 0; i < static_cast<size_t>(st.w) * st.h; ++i)
        std::swap(p[3 * i], p[3 * i + 2]);
    }
#endif
    out.channels = st.ch;
    out.pixels = std::move(buf);
    out.pixelBytes = bytes;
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

#ifndef WB_FAST_IMAGE_DECODER_CORE_ONLY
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

  static inline std::string poolKey(const std::string &diskPath, uint8_t mode) {
    if (mode == 0)
      return diskPath;
    std::string k;
    k.reserve(diskPath.size() + 3);
    k.append(diskPath);
    k.append("#m");
    k.push_back(static_cast<char>('0' + mode));
    return k;
  }

  void PreloadPool::enqueue(const std::string &diskPath, uint8_t mode) {
    if (!mActive.load(std::memory_order_acquire) || diskPath.empty())
      return;
    std::string key = poolKey(diskPath, mode);
    {
      std::lock_guard<std::mutex> lk(mMutex);
      auto it = mState.find(key);
      if (it != mState.end())
        return;
      mState[key] = STATUS_QUEUED;
      mFiles.push_back({diskPath, std::move(key), mode});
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
    const uint8_t mode = detectTextureMode(tex);
    const WbNode *protoNode = tex->containingProto(false);
    const QString scope = (protoNode && protoNode->proto()) ? protoNode->proto()->url() : QString();
    std::string rawKey;
    rawKey.reserve(scope.size() + 3 + raw.size());
    rawKey.append(scope.toUtf8().constData());
    rawKey.push_back('|');
    rawKey.push_back(static_cast<char>('0' + mode));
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
    enqueue(key, mode);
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
    enqueueSubtree(root);
    {
      std::lock_guard<std::mutex> lk(mMutex);
      mNoMoreWork = true;
    }
    mCvWork.notify_all();
  }

  bool PreloadPool::take(const std::string &diskPath, uint8_t expectedMode, WbDecodedImage &out) {
    const std::string key = poolKey(diskPath, expectedMode);
    std::unique_lock<std::mutex> lk(mMutex);
    auto st = mState.find(key);
    if (st == mState.end())
      return false;
    if (st->second == STATUS_QUEUED) {
      st->second = STATUS_CONSUMED;
      lk.unlock();
      return decodeFile(diskPath, mQuality, expectedMode, out);
    }
    while (st->second == STATUS_DECODING && !mStop.load(std::memory_order_relaxed))
      mCvReady.wait(lk);
    if (st->second == STATUS_READY) {
      auto it = mReady.find(key);
      st->second = STATUS_CONSUMED;
      if (it != mReady.end()) {
        const size_t sz = it->second.pixelBytes;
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
      std::string key;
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
          const WorkItem &item = mFiles[mNextIdx++];
          auto st = mState.find(item.key);
          if (st != mState.end() && st->second == STATUS_QUEUED) {
            st->second = STATUS_DECODING;
            ++mInFlight;
            path = item.path;
            key = item.key;
            mode = item.mode;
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
        auto st = mState.find(key);
        if (st != mState.end() && st->second == STATUS_DECODING) {
          if (ok) {
            mReadyBytes += img.pixelBytes;
            mReady.emplace(key, std::move(img));
            st->second = STATUS_READY;
          } else {
            st->second = STATUS_CONSUMED;
          }
        }
        mCvWork.notify_one();
      }
      mCvReady.notify_all();
    }
  }
#endif  // !WB_FAST_IMAGE_DECODER_CORE_ONLY

}  // namespace WbFastImageDecoder

#endif  // WB_FAST_IMAGE_DECODER_IMPL
