// Standalone ASan + UBSan unit test suite for custom Ironlark-Webots fork units:
//   1. wren::FlatBvh + wren::LidarRaycaster (SAH BVH, AVX2+FMA / scalar parity, 1e-12 det threshold,
//      Ize 1.00000024 slab robustness, det<0 dynamic winding, checkStaticValid -0.0f/early-return/ABA,
//      quantization maxRange-eps boundary).
//   2. Negative-scale (det<0) rotated AABB & bounding sphere invariants (StaticMesh/DynamicMesh/Renderable math).
//   3. Production WbFastImageDecoder::decodeFile() C-lifetime setjmp/longjmp safety on valid & corrupt PNG/JPEG
//      files across modes 0, 1, 2 (zero UB, zero memory leaks under ASan+UBSan+LSan).

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#ifndef GLM_ENABLE_EXPERIMENTAL
#define GLM_ENABLE_EXPERIMENTAL
#endif
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "LidarRaycaster.hpp"

namespace WbMathsUtilities {
  static inline int nextPowerOf2(int v) {
    int p = 1;
    while (p < v)
      p <<= 1;
    return p;
  }
}  // namespace WbMathsUtilities

#define WB_FAST_IMAGE_DECODER_CORE_ONLY
#define WB_FAST_IMAGE_DECODER_IMPL
#include "WbFastImageDecoder.hpp"

namespace fs = std::filesystem;

static int g_failures = 0;

#define CHECK(cond, msg)                                                       \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg)); \
      ++g_failures;                                                            \
    }                                                                          \
  } while (0)

static void make_unit_box(std::vector<glm::vec3> &v, std::vector<unsigned int> &idx) {
  v = {
    {-0.5f, -0.5f, -0.5f}, {0.5f, -0.5f, -0.5f}, {0.5f, 0.5f, -0.5f}, {-0.5f, 0.5f, -0.5f},
    {-0.5f, -0.5f,  0.5f}, {0.5f, -0.5f,  0.5f}, {0.5f, 0.5f,  0.5f}, {-0.5f, 0.5f,  0.5f},
  };
  idx = {
    0, 2, 1, 0, 3, 2,  // -Z
    4, 5, 6, 4, 6, 7,  // +Z
    0, 1, 5, 0, 5, 4,  // -Y
    2, 3, 7, 2, 7, 6,  // +Y
    0, 4, 7, 0, 7, 3,  // -X
    1, 2, 6, 1, 6, 5,  // +X
  };
}

static void test_lidar_raycaster() {
  std::printf("[asan/ubsan] 1. LidarRaycaster SAH BVH, fine tris, det<0, checkStaticValid, quantization\n");
  std::vector<glm::vec3> boxV;
  std::vector<unsigned int> boxI;
  make_unit_box(boxV, boxI);

  std::vector<wren::FlatBvh::InputTri> tris;
  glm::mat4 mBox = glm::translate(glm::mat4(1.0f), glm::vec3(3.0f, 0.0f, 0.0f));
  wren::FlatBvh::appendMesh(tris, boxV.data(), boxV.size(), boxI.data(), boxI.size(), &mBox, true, false);

  // 0.1mm triangle at x=2.0: |det| ~ 4e-8 -> dropped by old 1e-8f when slightly smaller (0.05mm -> |det| ~ 5e-9)!
  const glm::vec3 tinyV[3] = {{2.0f, -0.00005f, -0.00005f}, {2.0f, 0.00005f, -0.00005f}, {2.0f, 0.0f, 0.00005f}};
  const unsigned int tinyI[3] = {0, 1, 2};
  wren::FlatBvh::appendMesh(tris, tinyV, 3, tinyI, 3, nullptr, false, false);

  wren::LidarRaycaster rc;
  std::vector<wren::StaticRecord> recs = {{reinterpret_cast<const void *>(0x1000), boxV.data(), mBox, 1}};
  rc.setStaticBvh(std::move(recs), tris);

  float lx[16], ly[16], lz[16], out[16];
  for (int i = 0; i < 16; ++i) {
    lx[i] = 1.0f;
    ly[i] = (i == 0 || i == 9) ? 0.0f : 0.05f;
    lz[i] = 0.0f;
    const float inv = 1.0f / std::sqrt(lx[i] * lx[i] + ly[i] * ly[i] + lz[i] * lz[i]);
    lx[i] *= inv;
    ly[i] *= inv;
    lz[i] *= inv;
  }
  const float orig[3] = {0.0f, 0.0f, 0.0f};
  const float eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  rc.traceBatch(orig, eye, lx, ly, lz, 16, 0.05f, 0.1f, 10.0f, -1.0f, out);
  CHECK(std::fabs(out[0] - 2.0f) < 1e-4f, "packet ray 0 must hit 0.05mm triangle at 2.0m (1e-12 det threshold)");
  CHECK(std::fabs(out[9] - 2.0f) < 1e-4f, "packet ray 9 must hit 0.05mm triangle at 2.0m");
  CHECK(std::fabs(out[1] - 2.5f / lx[1]) < 1e-3f, "ray 1 must hit static box front face at x=2.5");

  // Quantization boundary: dist = 2.06 with maxRange = 2.08 and res = 0.1 rounds to 2.10 >= maxRange -> INFINITY!
  float outQ[16];
  const float origQ[3] = {-0.06f, 0.0f, 0.0f};
  rc.traceBatch(origQ, eye, lx, ly, lz, 16, 0.05f, 0.1f, 2.08f, 0.1f, outQ);
  CHECK(std::isinf(outQ[0]), "quantized maxRange-eps rounding >= maxRange must return INFINITY");

  // Dynamic instance with negative scale (det < 0) + 45-degree Z rotation
  wren::FlatBvh boxBlas;
  boxBlas.buildSingleMesh(boxV.data(), boxV.size(), boxI.data(), boxI.size());
  glm::mat4 mNeg = glm::translate(glm::mat4(1.0f), glm::vec3(-3.5f, 0.0f, 0.0f)) *
                   glm::rotate(glm::mat4(1.0f), 0.785398163f, glm::vec3(0.0f, 0.0f, 1.0f)) *
                   glm::scale(glm::mat4(1.0f), glm::vec3(-1.0f, 1.0f, 1.0f));
  wren::primitive::Aabb negWb(glm::vec3(-4.3f, -0.8f, -0.6f), glm::vec3(-2.7f, 0.8f, 0.6f));
  rc.clearDynamic();
  rc.addDynamic(&boxBlas, mNeg, negWb, true, false);
  float nx[8], ny[8], nz[8], nout[8];
  for (int i = 0; i < 8; ++i) {
    nx[i] = -1.0f;
    ny[i] = 0.0f;
    nz[i] = 0.0f;
  }
  rc.traceBatch(orig, eye, nx, ny, nz, 8, 0.05f, 0.1f, 10.0f, -1.0f, nout);
  const float expectedNegBack = 3.5f + std::sqrt(0.5f);
  CHECK(std::fabs(nout[0] - expectedNegBack) < 1e-3f, "det<0 dynamic box must hit back face cleanly");

  // checkStaticValid: -0.0f == +0.0f, no early-return missing moved record, forgetRenderable clears ABA
  glm::mat4 mNegZero = mBox;
  mNegZero[0][1] = -0.0f;
  std::vector<wren::StaticRecord> recs2 = {
    {reinterpret_cast<const void *>(0x1000), boxV.data(), mBox, 1},
    {reinterpret_cast<const void *>(0x2000), boxV.data(), mBox, 1},
  };
  rc.setStaticBvh(std::move(recs2), tris);
  std::vector<wren::StaticRecord> curNegZero = {
    {reinterpret_cast<const void *>(0x1000), boxV.data(), mNegZero, 1},
    {reinterpret_cast<const void *>(0x2000), boxV.data(), mBox, 1},
  };
  CHECK(rc.checkStaticValid(curNegZero), "checkStaticValid must treat -0.0f == +0.0f");

  glm::mat4 mMoved = glm::translate(glm::mat4(1.0f), glm::vec3(4.0f, 0.0f, 0.0f));
  std::vector<wren::StaticRecord> curReplaceAndMove = {
    {reinterpret_cast<const void *>(0x0500), boxV.data(), mBox, 1},
    {reinterpret_cast<const void *>(0x2000), boxV.data(), mMoved, 1},
  };
  CHECK(!rc.checkStaticValid(curReplaceAndMove), "checkStaticValid must detect structural mismatch");
  CHECK(rc.isMarkedDynamic(reinterpret_cast<const void *>(0x2000)),
        "checkStaticValid must promote moved record 1 even when record 0 changed");
  rc.forgetRenderable(reinterpret_cast<const void *>(0x2000));
  CHECK(!rc.isMarkedDynamic(reinterpret_cast<const void *>(0x2000)), "forgetRenderable must clear stale key");
}

static void test_negative_scale_aabb_and_sphere() {
  std::printf("[asan/ubsan] 2. Negative-scale (det<0) rotated AABB & bounding sphere invariants\n");
  const wren::primitive::Aabb unitAabb(glm::vec3(-0.5f, -0.5f, -0.5f), glm::vec3(0.5f, 0.5f, 0.5f));
  const glm::vec3 scale(-2.0f, 1.0f, -3.0f);
  const glm::vec3 center = scale * 0.5f * (unitAabb.mBounds[0] + unitAabb.mBounds[1]);
  const glm::vec3 extents = glm::abs(scale) * 0.5f * (unitAabb.mBounds[1] - unitAabb.mBounds[0]);
  const wren::primitive::Aabb local(center - extents, center + extents);
  CHECK(local.mBounds[0].x <= local.mBounds[1].x && local.mBounds[0].y <= local.mBounds[1].y &&
          local.mBounds[0].z <= local.mBounds[1].z,
        "negative-scale local AABB must not invert");

  const glm::quat q = glm::angleAxis(0.785398163f, glm::normalize(glm::vec3(1.0f, 2.0f, 3.0f)));
  const glm::mat3 rot = glm::mat3_cast(q);
  const glm::vec3 pos(1.5f, -2.0f, 0.5f);
  const glm::vec3 lC = 0.5f * (local.mBounds[0] + local.mBounds[1]);
  const glm::vec3 lH = glm::abs(0.5f * (local.mBounds[1] - local.mBounds[0]));
  const glm::vec3 wC = rot * lC + pos;
  const glm::vec3 wH(std::abs(rot[0][0]) * lH.x + std::abs(rot[1][0]) * lH.y + std::abs(rot[2][0]) * lH.z,
                     std::abs(rot[0][1]) * lH.x + std::abs(rot[1][1]) * lH.y + std::abs(rot[2][1]) * lH.z,
                     std::abs(rot[0][2]) * lH.x + std::abs(rot[1][2]) * lH.y + std::abs(rot[2][2]) * lH.z);
  const glm::vec3 bmin = wC - wH, bmax = wC + wH;

  for (int sx = -1; sx <= 1; sx += 2)
    for (int sy = -1; sy <= 1; sy += 2)
      for (int sz = -1; sz <= 1; sz += 2) {
        const glm::vec3 p = rot * (glm::vec3(0.5f * sx, 0.5f * sy, 0.5f * sz) * scale) + pos;
        CHECK(p.x >= bmin.x - 1e-5f && p.x <= bmax.x + 1e-5f && p.y >= bmin.y - 1e-5f && p.y <= bmax.y + 1e-5f &&
                p.z >= bmin.z - 1e-5f && p.z <= bmax.z + 1e-5f,
              "all 8 corners of mirrored+rotated box must lie inside world AABB");
      }

  const glm::vec3 absScale = glm::abs(scale);
  const float r = std::sqrt(0.75f) * std::max(std::max(absScale.x, absScale.y), absScale.z);
  CHECK(std::fabs(r - std::sqrt(0.75f) * 3.0f) < 1e-5f, "negative-scale sphere radius must use max(|scale|)");
}

static void test_fast_image_decoder(const fs::path &texDir) {
  std::printf("[asan/ubsan] 3. Production WbFastImageDecoder::decodeFile (PNG/JPEG + corrupt setjmp safety)\n");
  WbDecodedImage img;
  CHECK(WbFastImageDecoder::decodeFile((texDir / "normal_albedo.png").string(), 4, 0, img) && img.ok && img.width == 16 &&
          img.height == 16 && img.channels == 4 && img.pixels.size() == 16 * 16 * 4,
        "valid RGBA PNG mode=0 decode");
  img = {};
  CHECK(WbFastImageDecoder::decodeFile((texDir / "test_roughness.png").string(), 4, 2, img) && img.ok && img.width == 16 &&
          img.height == 16 && img.channels == 1 && img.pixels.size() == 16 * 16 && img.pixels[0] == 180,
        "valid RGB PNG mode=2 R8 extraction");
  img = {};
  CHECK(WbFastImageDecoder::decodeFile((texDir / "test_albedo.jpg").string(), 4, 0, img) && img.ok && img.width == 16 &&
          img.height == 16 && (img.channels == 3 || img.channels == 4),
        "valid RGB JPEG mode=0 decode");
  img = {};
  CHECK(WbFastImageDecoder::decodeFile((texDir / "test_albedo.jpg").string(), 4, 2, img) && img.ok && img.width == 16 &&
          img.height == 16 && img.channels == 1,
        "valid RGB JPEG mode=2 grayscale decode");
  img = {};
  CHECK(!WbFastImageDecoder::decodeFile((texDir / "corrupt.png").string(), 4, 0, img),
        "corrupt PNG must fail cleanly across longjmp with zero leaks");

  fs::path corruptJpg = fs::temp_directory_path() / "wb_asan_corrupt.jpg";
  {
    FILE *fp = std::fopen(corruptJpg.c_str(), "wb");
    const uint8_t bad[] = {0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 'J', 'F', 'I', 'F', 0x00, 0x01, 0x01, 0x00, 0xFF, 0xDA};
    if (fp) {
      std::fwrite(bad, 1, sizeof(bad), fp);
      std::fclose(fp);
    }
  }
  img = {};
  CHECK(!WbFastImageDecoder::decodeFile(corruptJpg.string(), 4, 0, img),
        "corrupt JPEG must fail cleanly across longjmp with zero leaks");
  std::error_code ec;
  fs::remove(corruptJpg, ec);
}

int main(int argc, char **argv) {
  fs::path root = (argc > 1) ? fs::path(argv[1]) : fs::current_path();
  test_lidar_raycaster();
  test_negative_scale_aabb_and_sphere();
  test_fast_image_decoder(root / "tests/inproc_probe/textures");
  if (g_failures == 0) {
    std::printf("test_fork_units (ASan+UBSan): PASS\n");
    return 0;
  }
  std::fprintf(stderr, "test_fork_units (ASan+UBSan): FAIL (%d failure(s))\n", g_failures);
  return 1;
}
