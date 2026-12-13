#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

#if defined(__AVX2__)
#include <immintrin.h>
#endif

namespace WbDxtCompressor {

namespace {

static constexpr uint8_t kColorLut[4] = {1, 3, 2, 0};
static constexpr uint8_t kAlphaLut[8] = {1, 7, 6, 5, 4, 3, 2, 0};

// Real-time van Waveren inset bounding-box DXT1/BC1 color block encoder with
// exact 3D Euclidean L2 projection onto the collinear 4-color palette (c1..c3..c2..c0).
static inline void encodeColorBlock(uint8_t *dst, const uint8_t *block) {
  int minR, minG, minB, maxR, maxG, maxB;

#if defined(__AVX2__)
  const __m256i p0 = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(block));
  const __m256i p1 = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(block + 32));
  __m256i vmin = _mm256_min_epu8(p0, p1);
  __m256i vmax = _mm256_max_epu8(p0, p1);
  // Reduce 8 RGBA pixels (256-bit) -> 4 -> 2 -> 1
  __m128i mn128 = _mm_min_epu8(_mm256_castsi256_si128(vmin), _mm256_extracti128_si256(vmin, 1));
  __m128i mx128 = _mm_max_epu8(_mm256_castsi256_si128(vmax), _mm256_extracti128_si256(vmax, 1));
  mn128 = _mm_min_epu8(mn128, _mm_srli_si128(mn128, 8));
  mx128 = _mm_max_epu8(mx128, _mm_srli_si128(mx128, 8));
  mn128 = _mm_min_epu8(mn128, _mm_srli_si128(mn128, 4));
  mx128 = _mm_max_epu8(mx128, _mm_srli_si128(mx128, 4));
  const uint32_t mn32 = static_cast<uint32_t>(_mm_cvtsi128_si32(mn128));
  const uint32_t mx32 = static_cast<uint32_t>(_mm_cvtsi128_si32(mx128));
  minR = static_cast<int>(mn32 & 0xFFu);
  minG = static_cast<int>((mn32 >> 8) & 0xFFu);
  minB = static_cast<int>((mn32 >> 16) & 0xFFu);
  maxR = static_cast<int>(mx32 & 0xFFu);
  maxG = static_cast<int>((mx32 >> 8) & 0xFFu);
  maxB = static_cast<int>((mx32 >> 16) & 0xFFu);
#else
  minR = minG = minB = 255;
  maxR = maxG = maxB = 0;
  for (int i = 0; i < 64; i += 4) {
    if (block[i] < minR) minR = block[i];
    if (block[i] > maxR) maxR = block[i];
    if (block[i + 1] < minG) minG = block[i + 1];
    if (block[i + 1] > maxG) maxG = block[i + 1];
    if (block[i + 2] < minB) minB = block[i + 2];
    if (block[i + 2] > maxB) maxB = block[i + 2];
  }
#endif

  // Van Waveren bounding-box inset by 1/16th of span
  const int insetR = (maxR - minR) >> 4;
  const int insetG = (maxG - minG) >> 4;
  const int insetB = (maxB - minB) >> 4;
  const int hiR = maxR - insetR;
  const int hiG = maxG - insetG;
  const int hiB = maxB - insetB;
  const int loR = minR + insetR;
  const int loG = minG + insetG;
  const int loB = minB + insetB;

  uint16_t c0 = static_cast<uint16_t>(((hiR & 0xF8) << 8) | ((hiG & 0xFC) << 3) | (hiB >> 3));
  uint16_t c1 = static_cast<uint16_t>(((loR & 0xF8) << 8) | ((loG & 0xFC) << 3) | (loB >> 3));

  if (c0 == c1) {
    dst[0] = static_cast<uint8_t>(c0 & 0xFFu);
    dst[1] = static_cast<uint8_t>(c0 >> 8);
    dst[2] = dst[0];
    dst[3] = dst[1];
    dst[4] = dst[5] = dst[6] = dst[7] = 0;
    return;
  }
  if (c0 < c1) {
    const uint16_t tmp = c0;
    c0 = c1;
    c1 = tmp;
  }

  dst[0] = static_cast<uint8_t>(c0 & 0xFFu);
  dst[1] = static_cast<uint8_t>(c0 >> 8);
  dst[2] = static_cast<uint8_t>(c1 & 0xFFu);
  dst[3] = static_cast<uint8_t>(c1 >> 8);

  // Decode exact GPU RGB888 endpoints from RGB565
  const int r0 = ((c0 >> 11) & 31) * 255 / 31;
  const int g0 = ((c0 >> 5) & 63) * 255 / 63;
  const int b0 = (c0 & 31) * 255 / 31;
  const int r1 = ((c1 >> 11) & 31) * 255 / 31;
  const int g1 = ((c1 >> 5) & 63) * 255 / 63;
  const int b1 = (c1 & 31) * 255 / 31;

  const int dr = r0 - r1;
  const int dg = g0 - g1;
  const int db = b0 - b1;
  const int dist2 = dr * dr + dg * dg + db * db;
  const int base6 = 6 * (r1 * dr + g1 * dg + b1 * db);
  const int th0 = base6 + dist2;
  const int th1 = base6 + 3 * dist2;
  const int th2 = base6 + 5 * dist2;

#if defined(__AVX2__)
  // Compute 6 * (r*dr + g*dg + b*db) for 8 pixels at a time using vpmaddwd!
  const __m256i coeff = _mm256_set1_epi64x(
      (static_cast<int64_t>(static_cast<uint16_t>(static_cast<int16_t>(6 * dr)))) |
      (static_cast<int64_t>(static_cast<uint16_t>(static_cast<int16_t>(6 * dg))) << 16) |
      (static_cast<int64_t>(static_cast<uint16_t>(static_cast<int16_t>(6 * db))) << 32));
  const __m256i vth0 = _mm256_set1_epi32(th0);
  const __m256i vth1 = _mm256_set1_epi32(th1);
  const __m256i vth2 = _mm256_set1_epi32(th2);

  auto eval8 = [&](const __m256i px) -> uint32_t {
    // Unpack 4 pixels in lo lane and 4 pixels in hi lane to 16-bit ints
    // Lane 0 (pixels 0..3): lo128 -> 2x 128-bit unpacks
    const __m128i lo128 = _mm256_castsi256_si128(px);
    const __m128i hi128 = _mm256_extracti128_si256(px, 1);
    const __m256i u0 = _mm256_cvtepu8_epi16(lo128);  // pixels 0..3 as 4x int16 (r,g,b,a)
    const __m256i u1 = _mm256_cvtepu8_epi16(hi128);  // pixels 4..7 as 4x int16 (r,g,b,a)
    const __m256i m0 = _mm256_madd_epi16(u0, coeff);  // [r*dr+g*dg, b*db, ...] for px 0..3
    const __m256i m1 = _mm256_madd_epi16(u1, coeff);  // for px 4..7
    // Horizontal add adjacent int32 pairs: produces [d0, d1, d4, d5, d2, d3, d6, d7]
    const __m256i h = _mm256_hadd_epi32(m0, m1);
    // Reorder to [d0, d1, d2, d3, d4, d5, d6, d7]
    const __m256i dots = _mm256_permute4x64_epi64(h, _MM_SHUFFLE(3, 1, 2, 0));

    // Compare against thresholds (signed int32): cmpgt gives -1 if true, 0 if false
    const __m256i c0m = _mm256_cmpgt_epi32(dots, vth0);
    const __m256i c1m = _mm256_cmpgt_epi32(dots, vth1);
    const __m256i c2m = _mm256_cmpgt_epi32(dots, vth2);
    // Count = -(c0m + c1m + c2m) in [0..3]
    const __m256i cnt = _mm256_sub_epi32(_mm256_setzero_si256(), _mm256_add_epi32(_mm256_add_epi32(c0m, c1m), c2m));
    alignas(32) int32_t tmp[8];
    _mm256_store_si256(reinterpret_cast<__m256i *>(tmp), cnt);
    uint32_t out = 0;
    for (int k = 0; k < 8; ++k)
      out |= static_cast<uint32_t>(kColorLut[tmp[k]]) << (2 * k);
    return out;
  };

  const uint32_t idxLo = eval8(p0);
  const uint32_t idxHi = eval8(p1);
  const uint32_t mask = idxLo | (idxHi << 16);
  std::memcpy(dst + 4, &mask, 4);
#else
  uint32_t mask = 0;
  for (int i = 0; i < 16; ++i) {
    const int d6 = 6 * (block[4 * i] * dr + block[4 * i + 1] * dg + block[4 * i + 2] * db);
    const int cnt = (d6 > th0) + (d6 > th1) + (d6 > th2);
    mask |= static_cast<uint32_t>(kColorLut[cnt]) << (2 * i);
  }
  std::memcpy(dst + 4, &mask, 4);
#endif
}

static inline void encodeChannelBlock(uint8_t *dst, const uint8_t *block, int chOffset) {
  int minV = 255;
  int maxV = 0;
  for (int i = chOffset; i < 64; i += 4) {
    const int v = block[i];
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
  }
  dst[0] = static_cast<uint8_t>(maxV);
  dst[1] = static_cast<uint8_t>(minV);
  const int span = maxV - minV;
  if (span == 0) {
    std::memset(dst + 2, 0, 6);
    return;
  }
  // Exact 8-level midpoint quantization without division in inner loop:
  // level q = floor(((v - minV) * 14 + span) / (2 * span)) in [0..7]
  const uint32_t inv2Span = static_cast<uint32_t>((1u << 16) / (2u * static_cast<uint32_t>(span)) + 1u);
  uint64_t bits = 0;
  for (int i = 0; i < 16; ++i) {
    const uint32_t num = static_cast<uint32_t>(block[4 * i + chOffset] - minV) * 14u + static_cast<uint32_t>(span);
    uint32_t q = (num * inv2Span) >> 16;
    if (q > 7u)
      q = 7u;
    bits |= static_cast<uint64_t>(kAlphaLut[q]) << (3 * i);
  }
  dst[2] = static_cast<uint8_t>(bits & 0xFFu);
  dst[3] = static_cast<uint8_t>((bits >> 8) & 0xFFu);
  dst[4] = static_cast<uint8_t>((bits >> 16) & 0xFFu);
  dst[5] = static_cast<uint8_t>((bits >> 24) & 0xFFu);
  dst[6] = static_cast<uint8_t>((bits >> 32) & 0xFFu);
  dst[7] = static_cast<uint8_t>((bits >> 40) & 0xFFu);
}

static inline void encodeAlphaBlock(uint8_t *dst, const uint8_t *block) {
  encodeChannelBlock(dst, block, 3);
}

static inline void downsampleRgba2x(const uint8_t *src, int mw, int mh, uint8_t *out, int nw, int nh) {
  const size_t rowBytes = static_cast<size_t>(mw) * 4;
#if defined(__AVX2__)
  if ((mw & 7) == 0 && (mh & 1) == 0 && nw == (mw >> 1) && nh == (mh >> 1)) {
    const __m256i shufEven = _mm256_setr_epi8(
        0, 1, 2, 3, 8, 9, 10, 11, -1, -1, -1, -1, -1, -1, -1, -1,
        0, 1, 2, 3, 8, 9, 10, 11, -1, -1, -1, -1, -1, -1, -1, -1);
    const __m256i shufOdd = _mm256_setr_epi8(
        4, 5, 6, 7, 12, 13, 14, 15, -1, -1, -1, -1, -1, -1, -1, -1,
        4, 5, 6, 7, 12, 13, 14, 15, -1, -1, -1, -1, -1, -1, -1, -1);
    for (int y = 0; y < nh; ++y) {
      const uint8_t *r0 = src + static_cast<size_t>(2 * y) * rowBytes;
      const uint8_t *r1 = r0 + rowBytes;
      uint8_t *o = out + static_cast<size_t>(y) * nw * 4;
      for (int x = 0; x < nw; x += 4) {
        const __m256i v0 = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(r0 + static_cast<size_t>(x) * 8));
        const __m256i v1 = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(r1 + static_cast<size_t>(x) * 8));
        const __m256i vavg = _mm256_avg_epu8(v0, v1);
        const __m256i ev = _mm256_shuffle_epi8(vavg, shufEven);
        const __m256i od = _mm256_shuffle_epi8(vavg, shufOdd);
        const __m256i res = _mm256_avg_epu8(ev, od);
        // Low 64 bits of lane 0 = pixels 0,1; low 64 bits of lane 1 = pixels 2,3
        const __m128i lo = _mm256_castsi256_si128(res);
        const __m128i hi = _mm256_extracti128_si256(res, 1);
        const __m128i packed = _mm_unpacklo_epi64(lo, hi);
        _mm_storeu_si128(reinterpret_cast<__m128i *>(o + static_cast<size_t>(x) * 4), packed);
      }
    }
    return;
  }
#endif
  for (int y = 0; y < nh; ++y) {
    const int y0 = std::min(2 * y, mh - 1);
    const int y1 = std::min(2 * y + 1, mh - 1);
    const uint8_t *r0 = src + static_cast<size_t>(y0) * rowBytes;
    const uint8_t *r1 = src + static_cast<size_t>(y1) * rowBytes;
    uint8_t *o = out + static_cast<size_t>(y) * nw * 4;
    for (int x = 0; x < nw; ++x) {
      const size_t x0 = static_cast<size_t>(std::min(2 * x, mw - 1)) * 4;
      const size_t x1 = static_cast<size_t>(std::min(2 * x + 1, mw - 1)) * 4;
      for (int c = 0; c < 4; ++c)
        o[x * 4 + c] = static_cast<uint8_t>((r0[x0 + c] + r0[x1 + c] + r1[x0 + c] + r1[x1 + c] + 2) >> 2);
    }
  }
}

}  // namespace

void compressWithMipmaps(const uint8_t *rgba, int width, int height, bool hasAlpha, std::vector<uint8_t> &outData,
                         std::vector<int> &outOffsets, std::vector<int> &outSizes) {
  const int blockBytes = hasAlpha ? 16 : 8;

  size_t totalBytes = 0;
  int mipCount = 0;
  {
    int mw = width, mh = height;
    while (true) {
      totalBytes += static_cast<size_t>((mw + 3) / 4) * ((mh + 3) / 4) * blockBytes;
      ++mipCount;
      if (mw == 1 && mh == 1)
        break;
      mw = std::max(1, mw >> 1);
      mh = std::max(1, mh >> 1);
    }
  }

  outData.resize(totalBytes);
  outOffsets.clear();
  outSizes.clear();
  outOffsets.reserve(mipCount);
  outSizes.reserve(mipCount);

  std::vector<uint8_t> curBuf;
  std::vector<uint8_t> nextBuf;
  const uint8_t *src = rgba;
  int mw = width;
  int mh = height;
  size_t offset = 0;

  while (true) {
    const int bxCount = (mw + 3) / 4;
    const int byCount = (mh + 3) / 4;
    const int levelBytes = bxCount * byCount * blockBytes;
    outOffsets.push_back(static_cast<int>(offset));
    outSizes.push_back(levelBytes);
    uint8_t *dst = outData.data() + offset;

    const size_t rowBytes = static_cast<size_t>(mw) * 4;
    alignas(32) uint8_t block[64];
    if ((mw & 3) == 0 && (mh & 3) == 0) {
      for (int by = 0; by < byCount; ++by) {
        const uint8_t *r0 = src + static_cast<size_t>(by * 4) * rowBytes;
        const uint8_t *r1 = r0 + rowBytes;
        const uint8_t *r2 = r1 + rowBytes;
        const uint8_t *r3 = r2 + rowBytes;
        for (int bx = 0; bx < bxCount; ++bx) {
          const size_t xOff = static_cast<size_t>(bx) * 16;
          std::memcpy(block + 0, r0 + xOff, 16);
          std::memcpy(block + 16, r1 + xOff, 16);
          std::memcpy(block + 32, r2 + xOff, 16);
          std::memcpy(block + 48, r3 + xOff, 16);
          if (hasAlpha) {
            encodeAlphaBlock(dst, block);
            encodeColorBlock(dst + 8, block);
          } else {
            encodeColorBlock(dst, block);
          }
          dst += blockBytes;
        }
      }
    } else {
      for (int by = 0; by < byCount; ++by) {
        for (int bx = 0; bx < bxCount; ++bx) {
          for (int y = 0; y < 4; ++y) {
            const int sy = std::min(by * 4 + y, mh - 1);
            for (int x = 0; x < 4; ++x) {
              const int sx = std::min(bx * 4 + x, mw - 1);
              std::memcpy(block + (y * 4 + x) * 4, src + (static_cast<size_t>(sy) * mw + sx) * 4, 4);
            }
          }
          if (hasAlpha) {
            encodeAlphaBlock(dst, block);
            encodeColorBlock(dst + 8, block);
          } else {
            encodeColorBlock(dst, block);
          }
          dst += blockBytes;
        }
      }
    }

    offset += static_cast<size_t>(levelBytes);
    if (mw == 1 && mh == 1)
      break;

    const int nw = std::max(1, mw >> 1);
    const int nh = std::max(1, mh >> 1);
    nextBuf.resize(static_cast<size_t>(nw) * nh * 4);
    downsampleRgba2x(src, mw, mh, nextBuf.data(), nw, nh);
    curBuf.swap(nextBuf);
    src = curBuf.data();
    mw = nw;
    mh = nh;
  }
}

// Hardware BC5 (GL_COMPRESSED_RG_RGTC2) tangent-space normal map encoder with full mipmap chain.
// Encodes R (tangent X) and G (tangent Y) in two independent 8-bit BC4 blocks (16 bytes / 4x4 block).
void compressNormalBc5WithMipmaps(const uint8_t *rgba, int width, int height, std::vector<uint8_t> &outData,
                                  std::vector<int> &outOffsets, std::vector<int> &outSizes) {
  constexpr int blockBytes = 16;
  size_t totalBytes = 0;
  int mipCount = 0;
  {
    int mw = width, mh = height;
    while (true) {
      totalBytes += static_cast<size_t>((mw + 3) / 4) * ((mh + 3) / 4) * blockBytes;
      ++mipCount;
      if (mw == 1 && mh == 1)
        break;
      mw = std::max(1, mw >> 1);
      mh = std::max(1, mh >> 1);
    }
  }

  outData.resize(totalBytes);
  outOffsets.clear();
  outSizes.clear();
  outOffsets.reserve(mipCount);
  outSizes.reserve(mipCount);

  std::vector<uint8_t> curBuf;
  std::vector<uint8_t> nextBuf;
  const uint8_t *src = rgba;
  int mw = width;
  int mh = height;
  size_t offset = 0;

  while (true) {
    const int bxCount = (mw + 3) / 4;
    const int byCount = (mh + 3) / 4;
    const int levelBytes = bxCount * byCount * blockBytes;
    outOffsets.push_back(static_cast<int>(offset));
    outSizes.push_back(levelBytes);
    uint8_t *dst = outData.data() + offset;

    const size_t rowBytes = static_cast<size_t>(mw) * 4;
    alignas(32) uint8_t block[64];
    if ((mw & 3) == 0 && (mh & 3) == 0) {
      for (int by = 0; by < byCount; ++by) {
        const uint8_t *r0 = src + static_cast<size_t>(by * 4) * rowBytes;
        const uint8_t *r1 = r0 + rowBytes;
        const uint8_t *r2 = r1 + rowBytes;
        const uint8_t *r3 = r2 + rowBytes;
        for (int bx = 0; bx < bxCount; ++bx) {
          const size_t xOff = static_cast<size_t>(bx) * 16;
          std::memcpy(block + 0, r0 + xOff, 16);
          std::memcpy(block + 16, r1 + xOff, 16);
          std::memcpy(block + 32, r2 + xOff, 16);
          std::memcpy(block + 48, r3 + xOff, 16);
          encodeChannelBlock(dst, block, 0);
          encodeChannelBlock(dst + 8, block, 1);
          dst += blockBytes;
        }
      }
    } else {
      for (int by = 0; by < byCount; ++by) {
        for (int bx = 0; bx < bxCount; ++bx) {
          for (int y = 0; y < 4; ++y) {
            const int sy = std::min(by * 4 + y, mh - 1);
            for (int x = 0; x < 4; ++x) {
              const int sx = std::min(bx * 4 + x, mw - 1);
              std::memcpy(block + (y * 4 + x) * 4, src + (static_cast<size_t>(sy) * mw + sx) * 4, 4);
            }
          }
          encodeChannelBlock(dst, block, 0);
          encodeChannelBlock(dst + 8, block, 1);
          dst += blockBytes;
        }
      }
    }

    offset += static_cast<size_t>(levelBytes);
    if (mw == 1 && mh == 1)
      break;

    const int nw = std::max(1, mw >> 1);
    const int nh = std::max(1, mh >> 1);
    nextBuf.resize(static_cast<size_t>(nw) * nh * 4);
    downsampleRgba2x(src, mw, mh, nextBuf.data(), nw, nh);
    curBuf.swap(nextBuf);
    src = curBuf.data();
    mw = nw;
    mh = nh;
  }
}

}  // namespace WbDxtCompressor
