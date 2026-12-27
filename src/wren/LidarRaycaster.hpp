// Flat world-space SAH BVH + AVX2 8-ray packet LiDAR raycaster for WREN.
// Replaces 6-face OpenGL cubemap rasterization + 9-tap merge_spherical shader + glReadPixels
// with exact analytical ray-triangle intersection in sub-millisecond wall time on CPU.

#ifndef LIDAR_RAYCASTER_HPP
#define LIDAR_RAYCASTER_HPP

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#if defined(__AVX2__) && defined(__FMA__)
#include <immintrin.h>
#endif

#include "Constants.hpp"
#include "Primitive.hpp"

namespace wren {

  struct BvhNode {
    float bmin[3];
    int32_t leftFirst;  // leaf: first tri index; internal: left child index (right = left + 1)
    float bmax[3];
    int32_t count;      // >0 => leaf with 'count' triangles; 0 => internal node
  };
  static_assert(sizeof(BvhNode) == 32, "BvhNode must be 32 bytes");

  struct RayTri {
    float v0[3];
    float e1[3];
    float e2[3];
    uint8_t faceCulling;
    uint8_t flipWinding;  // invertFrontFace (vertex transform already handles det(model) < 0)
    uint8_t pad[2];
  };
  static_assert(sizeof(RayTri) == 40, "RayTri must be 40 bytes");

  struct FlatBvh {
    std::vector<BvhNode> nodes;
    std::vector<RayTri> tris;

    bool empty() const { return tris.empty(); }

    void clear() {
      nodes.clear();
      tris.clear();
    }

    struct InputTri {
      RayTri t;
      float bmin[3];
      float bmax[3];
      float cent[3];
    };

    static void appendMesh(std::vector<InputTri> &dst, const glm::vec3 *coords, size_t vertexCount,
                           const unsigned int *indices, size_t indexCount, const glm::mat4 *model, bool faceCulling,
                           bool invertFrontFace) {
      const size_t nTri = indexCount / 3;
      if (nTri == 0 || vertexCount == 0)
        return;
      const uint8_t flip = invertFrontFace ? 1 : 0;
      if (model && std::abs(glm::determinant(glm::mat3(*model))) < 1e-12f)
        return;
      const uint8_t fc = faceCulling ? 1 : 0;

      for (size_t i = 0; i < nTri; ++i) {
        const unsigned int i0 = indices[i * 3 + 0];
        const unsigned int i1 = indices[i * 3 + 1];
        const unsigned int i2 = indices[i * 3 + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount)
          continue;
        glm::vec3 p0 = coords[i0];
        glm::vec3 p1 = coords[i1];
        glm::vec3 p2 = coords[i2];
        if (model) {
          p0 = glm::vec3(*model * glm::vec4(p0, 1.0f));
          p1 = glm::vec3(*model * glm::vec4(p1, 1.0f));
          p2 = glm::vec3(*model * glm::vec4(p2, 1.0f));
        }
        const glm::vec3 e1 = p1 - p0;
        const glm::vec3 e2 = p2 - p0;
        const glm::vec3 cr = glm::cross(e1, e2);
        if (glm::dot(cr, cr) <= 1e-24f)
          continue;

        InputTri bt;
        bt.t.v0[0] = p0.x;
        bt.t.v0[1] = p0.y;
        bt.t.v0[2] = p0.z;
        bt.t.e1[0] = e1.x;
        bt.t.e1[1] = e1.y;
        bt.t.e1[2] = e1.z;
        bt.t.e2[0] = e2.x;
        bt.t.e2[1] = e2.y;
        bt.t.e2[2] = e2.z;
        bt.t.faceCulling = fc;
        bt.t.flipWinding = flip;
        bt.t.pad[0] = bt.t.pad[1] = 0;
        for (int a = 0; a < 3; ++a) {
          const float c0 = p0[a], c1 = p1[a], c2 = p2[a];
          bt.bmin[a] = std::min({c0, c1, c2});
          bt.bmax[a] = std::max({c0, c1, c2});
          bt.cent[a] = (c0 + c1 + c2) * (1.0f / 3.0f);
        }
        dst.push_back(bt);
      }
    }

    void buildFromInput(const std::vector<InputTri> &buildTris) {
      nodes.clear();
      tris.clear();
      const int count = static_cast<int>(buildTris.size());
      if (count == 0)
        return;

      std::vector<int> order(count);
      for (int i = 0; i < count; ++i)
        order[i] = i;

      nodes.reserve(static_cast<size_t>(count) * 2);
      nodes.push_back({});

      auto halfArea = [](const float mn[3], const float mx[3]) -> float {
        const float dx = mx[0] - mn[0];
        const float dy = mx[1] - mn[1];
        const float dz = mx[2] - mn[2];
        return dx * dy + dy * dz + dz * dx;
      };

      constexpr int kLeafMax = 8;
      constexpr int kBins = 8;
      constexpr int kMaxDepth = 28;
      auto subdivide = [&](auto &&self, int nodeIdx, int first, int cnt, int depth, int badSplits) -> void {
        BvhNode &nd = nodes[nodeIdx];
        nd.bmin[0] = nd.bmin[1] = nd.bmin[2] = 1e30f;
        nd.bmax[0] = nd.bmax[1] = nd.bmax[2] = -1e30f;
        float cmin[3] = {1e30f, 1e30f, 1e30f};
        float cmax[3] = {-1e30f, -1e30f, -1e30f};
        for (int i = first; i < first + cnt; ++i) {
          const InputTri &bt = buildTris[order[i]];
          for (int a = 0; a < 3; ++a) {
            if (bt.bmin[a] < nd.bmin[a])
              nd.bmin[a] = bt.bmin[a];
            if (bt.bmax[a] > nd.bmax[a])
              nd.bmax[a] = bt.bmax[a];
            if (bt.cent[a] < cmin[a])
              cmin[a] = bt.cent[a];
            if (bt.cent[a] > cmax[a])
              cmax[a] = bt.cent[a];
          }
        }
        if (cnt <= kLeafMax || depth >= kMaxDepth) {
          nd.leftFirst = first;
          nd.count = cnt;
          return;
        }

        // Single pass over triangles populates all 3 axes' SAH bins simultaneously (3x fewer random gathers).
        float span[3] = {cmax[0] - cmin[0], cmax[1] - cmin[1], cmax[2] - cmin[2]};
        float scale[3] = {
          span[0] > 1e-6f ? static_cast<float>(kBins) / span[0] : 0.0f,
          span[1] > 1e-6f ? static_cast<float>(kBins) / span[1] : 0.0f,
          span[2] > 1e-6f ? static_cast<float>(kBins) / span[2] : 0.0f,
        };
        float binMin[3][kBins][3], binMax[3][kBins][3];
        int binCnt[3][kBins] = {};
        for (int a = 0; a < 3; ++a) {
          for (int b = 0; b < kBins; ++b) {
            binMin[a][b][0] = binMin[a][b][1] = binMin[a][b][2] = 1e30f;
            binMax[a][b][0] = binMax[a][b][1] = binMax[a][b][2] = -1e30f;
          }
        }
        for (int i = first; i < first + cnt; ++i) {
          const InputTri &bt = buildTris[order[i]];
          for (int a = 0; a < 3; ++a) {
            if (scale[a] == 0.0f)
              continue;
            const int b = std::clamp(static_cast<int>((bt.cent[a] - cmin[a]) * scale[a]), 0, kBins - 1);
            ++binCnt[a][b];
            float *mn = binMin[a][b];
            float *mx = binMax[a][b];
            mn[0] = std::min(mn[0], bt.bmin[0]);
            mn[1] = std::min(mn[1], bt.bmin[1]);
            mn[2] = std::min(mn[2], bt.bmin[2]);
            mx[0] = std::max(mx[0], bt.bmax[0]);
            mx[1] = std::max(mx[1], bt.bmax[1]);
            mx[2] = std::max(mx[2], bt.bmax[2]);
          }
        }

        int bestAxis = -1;
        float bestPos = 0.0f;
        const float parentArea = halfArea(nd.bmin, nd.bmax);
        float bestCost = static_cast<float>(cnt) * parentArea;
        for (int a = 0; a < 3; ++a) {
          if (scale[a] == 0.0f)
            continue;
          float lArea[kBins - 1], rArea[kBins - 1];
          int lCnt[kBins - 1], rCnt[kBins - 1];
          float lMn[3] = {1e30f, 1e30f, 1e30f}, lMx[3] = {-1e30f, -1e30f, -1e30f};
          float rMn[3] = {1e30f, 1e30f, 1e30f}, rMx[3] = {-1e30f, -1e30f, -1e30f};
          int lc = 0, rc = 0;
          for (int b = 0; b < kBins - 1; ++b) {
            lc += binCnt[a][b];
            lMn[0] = std::min(lMn[0], binMin[a][b][0]);
            lMn[1] = std::min(lMn[1], binMin[a][b][1]);
            lMn[2] = std::min(lMn[2], binMin[a][b][2]);
            lMx[0] = std::max(lMx[0], binMax[a][b][0]);
            lMx[1] = std::max(lMx[1], binMax[a][b][1]);
            lMx[2] = std::max(lMx[2], binMax[a][b][2]);
            lCnt[b] = lc;
            lArea[b] = lc ? halfArea(lMn, lMx) : 0.0f;

            const int rb = kBins - 1 - b;
            rc += binCnt[a][rb];
            rMn[0] = std::min(rMn[0], binMin[a][rb][0]);
            rMn[1] = std::min(rMn[1], binMin[a][rb][1]);
            rMn[2] = std::min(rMn[2], binMin[a][rb][2]);
            rMx[0] = std::max(rMx[0], binMax[a][rb][0]);
            rMx[1] = std::max(rMx[1], binMax[a][rb][1]);
            rMx[2] = std::max(rMx[2], binMax[a][rb][2]);
            rCnt[rb - 1] = rc;
            rArea[rb - 1] = rc ? halfArea(rMn, rMx) : 0.0f;
          }
          for (int b = 0; b < kBins - 1; ++b) {
            if (lCnt[b] == 0 || rCnt[b] == 0)
              continue;
            const float cost = 0.5f * parentArea + lCnt[b] * lArea[b] + rCnt[b] * rArea[b];
            if (cost < bestCost) {
              bestCost = cost;
              bestAxis = a;
              bestPos = cmin[a] + (b + 1) * (span[a] / static_cast<float>(kBins));
            }
          }
        }

        int leftCnt = 0;
        int nextBad = badSplits;
        if (bestAxis >= 0 && badSplits < 2) {
          int i = first;
          int j = first + cnt - 1;
          while (i <= j) {
            if (buildTris[order[i]].cent[bestAxis] < bestPos)
              ++i;
            else
              std::swap(order[i], order[j--]);
          }
          leftCnt = i - first;
          if (leftCnt > 0 && leftCnt < cnt)
            nextBad = (std::min(leftCnt, cnt - leftCnt) * 16 < cnt && cnt > 32) ? (nextBad + 1) : 0;
        }

        if (leftCnt <= 0 || leftCnt >= cnt) {
          // Balanced median split on longest centroid axis (prevents O(N^2) blowup on outliers/co-located tris)
          int axis = (span[1] > span[0]) ? 1 : 0;
          if (span[2] > span[axis])
            axis = 2;
          leftCnt = cnt / 2;
          std::nth_element(order.begin() + first, order.begin() + first + leftCnt, order.begin() + first + cnt,
                           [&](int a, int b) { return buildTris[a].cent[axis] < buildTris[b].cent[axis]; });
          nextBad = 0;
        }

        const int leftIdx = static_cast<int>(nodes.size());
        nodes.push_back({});
        nodes.push_back({});
        nodes[nodeIdx].leftFirst = leftIdx;
        nodes[nodeIdx].count = 0;
        self(self, leftIdx, first, leftCnt, depth + 1, nextBad);
        self(self, leftIdx + 1, first + leftCnt, cnt - leftCnt, depth + 1, nextBad);
      };

      subdivide(subdivide, 0, 0, count, 0, 0);

      tris.resize(count);
      for (int i = 0; i < count; ++i)
        tris[i] = buildTris[order[i]].t;
    }

    void buildSingleMesh(const glm::vec3 *coords, size_t vertexCount, const unsigned int *indices, size_t indexCount) {
      std::vector<InputTri> tmp;
      tmp.reserve(indexCount / 3);
      appendMesh(tmp, coords, vertexCount, indices, indexCount, nullptr, false, false);
      buildFromInput(tmp);
    }
  };

  inline float rayBoxNear(const float bmin[3], const float bmax[3], const float o[3], const float invD[3], float tMin,
                          float tMax) {
    const float tx0 = (bmin[0] - o[0]) * invD[0];
    const float tx1 = (bmax[0] - o[0]) * invD[0];
    const float ty0 = (bmin[1] - o[1]) * invD[1];
    const float ty1 = (bmax[1] - o[1]) * invD[1];
    const float tz0 = (bmin[2] - o[2]) * invD[2];
    const float tz1 = (bmax[2] - o[2]) * invD[2];
    const float t0 = std::max({tMin, std::min(tx0, tx1), std::min(ty0, ty1), std::min(tz0, tz1)});
    const float t1Box = std::min({std::max(tx0, tx1), std::max(ty0, ty1), std::max(tz0, tz1)}) * 1.00000024f;
    const float t1 = std::min(tMax, t1Box);
    return (t1 >= t0) ? t0 : 1e30f;
  }

  inline void traceScalarBvh(const FlatBvh &bvh, const float o[3], const float d[3], float tNear, float &tBest,
                             bool overrideCull, uint8_t ovFaceCull, uint8_t ovFlip) {
    if (bvh.nodes.empty())
      return;
    const float invD[3] = {
      std::abs(d[0]) > 1e-12f ? (1.0f / d[0]) : (d[0] >= 0.0f ? 1e12f : -1e12f),
      std::abs(d[1]) > 1e-12f ? (1.0f / d[1]) : (d[1] >= 0.0f ? 1e12f : -1e12f),
      std::abs(d[2]) > 1e-12f ? (1.0f / d[2]) : (d[2] >= 0.0f ? 1e12f : -1e12f),
    };
    const BvhNode *nodes = bvh.nodes.data();
    if (rayBoxNear(nodes[0].bmin, nodes[0].bmax, o, invD, tNear, tBest) >= tBest)
      return;

    const RayTri *tris = bvh.tris.data();
    int stack[64];
    int sp = 0;
    int cur = 0;
    for (;;) {
      const BvhNode &nd = nodes[cur];
      if (nd.count > 0) {
        const int end = nd.leftFirst + nd.count;
        for (int i = nd.leftFirst; i < end; ++i) {
          const RayTri &tr = tris[i];
          const uint8_t fc = overrideCull ? ovFaceCull : tr.faceCulling;
          const uint8_t fl = overrideCull ? ovFlip : tr.flipWinding;
          const float px = d[1] * tr.e2[2] - d[2] * tr.e2[1];
          const float py = d[2] * tr.e2[0] - d[0] * tr.e2[2];
          const float pz = d[0] * tr.e2[1] - d[1] * tr.e2[0];
          const float det = tr.e1[0] * px + tr.e1[1] * py + tr.e1[2] * pz;
          if (fc ? ((fl ? -det : det) < 1e-12f) : (std::abs(det) < 1e-12f))
            continue;
          const float invDet = 1.0f / det;
          const float tx = o[0] - tr.v0[0];
          const float ty = o[1] - tr.v0[1];
          const float tz = o[2] - tr.v0[2];
          const float u = (tx * px + ty * py + tz * pz) * invDet;
          if (u < 0.0f || u > 1.0f)
            continue;
          const float qx = ty * tr.e1[2] - tz * tr.e1[1];
          const float qy = tz * tr.e1[0] - tx * tr.e1[2];
          const float qz = tx * tr.e1[1] - ty * tr.e1[0];
          const float v = (d[0] * qx + d[1] * qy + d[2] * qz) * invDet;
          if (v < 0.0f || u + v > 1.0f)
            continue;
          const float t = (tr.e2[0] * qx + tr.e2[1] * qy + tr.e2[2] * qz) * invDet;
          if (t >= tNear && t < tBest)
            tBest = t;
        }
        if (sp == 0)
          break;
        cur = stack[--sp];
      } else {
        const int lc = nd.leftFirst;
        const int rc = lc + 1;
        float dl = rayBoxNear(nodes[lc].bmin, nodes[lc].bmax, o, invD, tNear, tBest);
        float dr = rayBoxNear(nodes[rc].bmin, nodes[rc].bmax, o, invD, tNear, tBest);
        int cNear = lc, cFar = rc;
        if (dl > dr) {
          std::swap(dl, dr);
          std::swap(cNear, cFar);
        }
        if (dl >= tBest) {
          if (sp == 0)
            break;
          cur = stack[--sp];
        } else {
          cur = cNear;
          if (dr < tBest)
            stack[sp++] = cFar;
        }
      }
    }
  }

#if defined(__AVX2__) && defined(__FMA__)
  // AVX2 8-ray coherent packet traversal (shared origin, 8 adjacent azimuth rays).
  inline int packetBoxHitMask(const float bmin[3], const float bmax[3], __m256 ox, __m256 oy, __m256 oz, __m256 ix, __m256 iy,
                              __m256 iz, __m256 tNearV, __m256 tBestV, float &minT0) {
    const __m256 tx0 = _mm256_mul_ps(_mm256_sub_ps(_mm256_set1_ps(bmin[0]), ox), ix);
    const __m256 tx1 = _mm256_mul_ps(_mm256_sub_ps(_mm256_set1_ps(bmax[0]), ox), ix);
    const __m256 ty0 = _mm256_mul_ps(_mm256_sub_ps(_mm256_set1_ps(bmin[1]), oy), iy);
    const __m256 ty1 = _mm256_mul_ps(_mm256_sub_ps(_mm256_set1_ps(bmax[1]), oy), iy);
    const __m256 tz0 = _mm256_mul_ps(_mm256_sub_ps(_mm256_set1_ps(bmin[2]), oz), iz);
    const __m256 tz1 = _mm256_mul_ps(_mm256_sub_ps(_mm256_set1_ps(bmax[2]), oz), iz);

    const __m256 t0 = _mm256_max_ps(
      tNearV, _mm256_max_ps(_mm256_min_ps(tx0, tx1), _mm256_max_ps(_mm256_min_ps(ty0, ty1), _mm256_min_ps(tz0, tz1))));
    const __m256 t1Box = _mm256_mul_ps(
      _mm256_min_ps(_mm256_max_ps(tx0, tx1), _mm256_min_ps(_mm256_max_ps(ty0, ty1), _mm256_max_ps(tz0, tz1))),
      _mm256_set1_ps(1.00000024f));
    const __m256 t1 = _mm256_min_ps(tBestV, t1Box);
    const __m256 hit = _mm256_cmp_ps(t1, t0, _CMP_GE_OQ);
    const int mask = _mm256_movemask_ps(hit);
    if (!mask) {
      minT0 = 1e30f;
      return 0;
    }
    // Extract representative near t from first hitting lane for near-child ordering
    alignas(32) float t0Arr[8];
    _mm256_store_ps(t0Arr, t0);
    minT0 = t0Arr[__builtin_ctz(mask)];
    return mask;
  }

  inline void tracePacket8Bvh(const FlatBvh &bvh, const float o[3], const float dx[8], const float dy[8], const float dz[8],
                              float tNear, float tBest[8], bool overrideCull, uint8_t ovFaceCull, uint8_t ovFlip) {
    if (bvh.nodes.empty())
      return;
    const __m256 ox = _mm256_set1_ps(o[0]);
    const __m256 oy = _mm256_set1_ps(o[1]);
    const __m256 oz = _mm256_set1_ps(o[2]);
    const __m256 dxv = _mm256_loadu_ps(dx);
    const __m256 dyv = _mm256_loadu_ps(dy);
    const __m256 dzv = _mm256_loadu_ps(dz);

    alignas(32) float ixArr[8], iyArr[8], izArr[8];
    for (int k = 0; k < 8; ++k) {
      ixArr[k] = std::abs(dx[k]) > 1e-12f ? (1.0f / dx[k]) : (dx[k] >= 0.0f ? 1e12f : -1e12f);
      iyArr[k] = std::abs(dy[k]) > 1e-12f ? (1.0f / dy[k]) : (dy[k] >= 0.0f ? 1e12f : -1e12f);
      izArr[k] = std::abs(dz[k]) > 1e-12f ? (1.0f / dz[k]) : (dz[k] >= 0.0f ? 1e12f : -1e12f);
    }
    const __m256 ix = _mm256_load_ps(ixArr);
    const __m256 iy = _mm256_load_ps(iyArr);
    const __m256 iz = _mm256_load_ps(izArr);
    const __m256 tNearV = _mm256_set1_ps(tNear);
    __m256 tBestV = _mm256_loadu_ps(tBest);

    const BvhNode *nodes = bvh.nodes.data();
    float rootT;
    if (!packetBoxHitMask(nodes[0].bmin, nodes[0].bmax, ox, oy, oz, ix, iy, iz, tNearV, tBestV, rootT))
      return;

    const __m256 zeroV = _mm256_setzero_ps();
    const __m256 epsPosV = _mm256_set1_ps(1e-12f);
    const __m256 epsNegV = _mm256_set1_ps(-1e-12f);
    const __m256 signMask = _mm256_set1_ps(-0.0f);

    const RayTri *tris = bvh.tris.data();
    int stack[64];
    int sp = 0;
    int cur = 0;
    for (;;) {
      const BvhNode &nd = nodes[cur];
      if (nd.count > 0) {
        const int end = nd.leftFirst + nd.count;
        for (int i = nd.leftFirst; i < end; ++i) {
          const RayTri &tr = tris[i];
          const uint8_t fc = overrideCull ? ovFaceCull : tr.faceCulling;
          const uint8_t fl = overrideCull ? ovFlip : tr.flipWinding;

          const __m256 e1x = _mm256_set1_ps(tr.e1[0]);
          const __m256 e1y = _mm256_set1_ps(tr.e1[1]);
          const __m256 e1z = _mm256_set1_ps(tr.e1[2]);
          const __m256 e2x = _mm256_set1_ps(tr.e2[0]);
          const __m256 e2y = _mm256_set1_ps(tr.e2[1]);
          const __m256 e2z = _mm256_set1_ps(tr.e2[2]);

          const __m256 px = _mm256_fmsub_ps(dyv, e2z, _mm256_mul_ps(dzv, e2y));
          const __m256 py = _mm256_fmsub_ps(dzv, e2x, _mm256_mul_ps(dxv, e2z));
          const __m256 pz = _mm256_fmsub_ps(dxv, e2y, _mm256_mul_ps(dyv, e2x));
          const __m256 det = _mm256_fmadd_ps(e1x, px, _mm256_fmadd_ps(e1y, py, _mm256_mul_ps(e1z, pz)));

          __m256 active;
          if (fc)
            active = fl ? _mm256_cmp_ps(det, epsNegV, _CMP_LE_OQ) : _mm256_cmp_ps(det, epsPosV, _CMP_GE_OQ);
          else
            active = _mm256_cmp_ps(_mm256_andnot_ps(signMask, det), epsPosV, _CMP_GE_OQ);
          if (!_mm256_movemask_ps(active))
            continue;

          const __m256 tx = _mm256_set1_ps(o[0] - tr.v0[0]);
          const __m256 ty = _mm256_set1_ps(o[1] - tr.v0[1]);
          const __m256 tz = _mm256_set1_ps(o[2] - tr.v0[2]);
          const __m256 uNum = _mm256_fmadd_ps(tx, px, _mm256_fmadd_ps(ty, py, _mm256_mul_ps(tz, pz)));
          const __m256 detSign = _mm256_and_ps(det, signMask);
          const __m256 absDet = _mm256_andnot_ps(signMask, det);
          const __m256 uSgn = _mm256_xor_ps(uNum, detSign);
          active = _mm256_and_ps(active, _mm256_and_ps(_mm256_cmp_ps(uSgn, zeroV, _CMP_GE_OQ), _mm256_cmp_ps(uSgn, absDet, _CMP_LE_OQ)));
          if (!_mm256_movemask_ps(active))
            continue;

          const __m256 qx = _mm256_set1_ps((o[1] - tr.v0[1]) * tr.e1[2] - (o[2] - tr.v0[2]) * tr.e1[1]);
          const __m256 qy = _mm256_set1_ps((o[2] - tr.v0[2]) * tr.e1[0] - (o[0] - tr.v0[0]) * tr.e1[2]);
          const __m256 qz = _mm256_set1_ps((o[0] - tr.v0[0]) * tr.e1[1] - (o[1] - tr.v0[1]) * tr.e1[0]);
          const __m256 vNum = _mm256_fmadd_ps(dxv, qx, _mm256_fmadd_ps(dyv, qy, _mm256_mul_ps(dzv, qz)));
          const __m256 vSgn = _mm256_xor_ps(vNum, detSign);
          active = _mm256_and_ps(active, _mm256_and_ps(_mm256_cmp_ps(vSgn, zeroV, _CMP_GE_OQ),
                                                       _mm256_cmp_ps(_mm256_add_ps(uSgn, vSgn), absDet, _CMP_LE_OQ)));
          if (!_mm256_movemask_ps(active))
            continue;

          const __m256 tNum = _mm256_fmadd_ps(e2x, qx, _mm256_fmadd_ps(e2y, qy, _mm256_mul_ps(e2z, qz)));
          const __m256 t = _mm256_div_ps(tNum, det);
          active = _mm256_and_ps(active, _mm256_and_ps(_mm256_cmp_ps(t, tNearV, _CMP_GE_OQ), _mm256_cmp_ps(t, tBestV, _CMP_LT_OQ)));
          tBestV = _mm256_blendv_ps(tBestV, t, active);
        }
        if (sp == 0)
          break;
        cur = stack[--sp];
      } else {
        const int lc = nd.leftFirst;
        const int rc = lc + 1;
        float dl, dr;
        const int ml = packetBoxHitMask(nodes[lc].bmin, nodes[lc].bmax, ox, oy, oz, ix, iy, iz, tNearV, tBestV, dl);
        const int mr = packetBoxHitMask(nodes[rc].bmin, nodes[rc].bmax, ox, oy, oz, ix, iy, iz, tNearV, tBestV, dr);
        if (ml && mr) {
          if (dl <= dr) {
            cur = lc;
            stack[sp++] = rc;
          } else {
            cur = rc;
            stack[sp++] = lc;
          }
        } else if (ml) {
          cur = lc;
        } else if (mr) {
          cur = rc;
        } else {
          if (sp == 0)
            break;
          cur = stack[--sp];
        }
      }
    }
    _mm256_storeu_ps(tBest, tBestV);
  }
#endif

  struct DynamicInstance {
    float invM[12];  // row-major 3x4 inverse model matrix (world -> object)
    float bmin[3];
    float bmax[3];
    const FlatBvh *blas;
    uint8_t faceCulling;
    uint8_t flipWinding;
  };

  struct StaticRecord {
    const void *renderable;
    const void *meshKey;
    glm::mat4 model;
    uint8_t flags;
  };

  class LidarRaycaster {
  public:
    void resetStatic() {
      mStaticBvh.clear();
      mStaticRecords.clear();
      mDynamicKeys.clear();
      mBuiltStatic = false;
    }

    bool isMarkedDynamic(const void *renderable) const {
      return std::binary_search(mDynamicKeys.begin(), mDynamicKeys.end(), renderable);
    }

    void markDynamic(const void *renderable) {
      auto it = std::lower_bound(mDynamicKeys.begin(), mDynamicKeys.end(), renderable);
      if (it == mDynamicKeys.end() || *it != renderable)
        mDynamicKeys.insert(it, renderable);
    }

    void forgetRenderable(const void *renderable) {
      auto it = std::lower_bound(mDynamicKeys.begin(), mDynamicKeys.end(), renderable);
      if (it != mDynamicKeys.end() && *it == renderable)
        mDynamicKeys.erase(it);
    }

    static bool mat4Equal(const glm::mat4 &a, const glm::mat4 &b) {
      const float *pa = &a[0][0];
      const float *pb = &b[0][0];
      for (int k = 0; k < 16; ++k) {
        if (pa[k] != pb[k])  // float compare treats -0.0f == +0.0f
          return false;
      }
      return true;
    }

    // Check if the static renderable list & matrices still match what was baked into mStaticBvh.
    // Any renderable whose matrix changed is automatically promoted to dynamic so it never triggers future rebuilds!
    bool checkStaticValid(const std::vector<StaticRecord> &cur) {
      if (!mBuiltStatic)
        return false;
      bool valid = (cur.size() == mStaticRecords.size());
      if (valid) {
        for (size_t i = 0; i < cur.size(); ++i) {
          if (cur[i].renderable != mStaticRecords[i].renderable || cur[i].meshKey != mStaticRecords[i].meshKey ||
              cur[i].flags != mStaticRecords[i].flags) {
            valid = false;
            break;
          }
          if (!mat4Equal(cur[i].model, mStaticRecords[i].model)) {
            markDynamic(cur[i].renderable);
            valid = false;
          }
        }
        if (valid)
          return true;
      }
      for (const auto &c : cur) {
        auto it = std::lower_bound(mStaticRecords.begin(), mStaticRecords.end(), c.renderable,
                                   [](const StaticRecord &r, const void *key) { return r.renderable < key; });
        if (it != mStaticRecords.end() && it->renderable == c.renderable && !mat4Equal(it->model, c.model))
          markDynamic(c.renderable);
      }
      return false;
    }

    void setStaticBvh(std::vector<StaticRecord> &&records, const std::vector<FlatBvh::InputTri> &worldTris) {
      mStaticRecords = std::move(records);
      std::sort(mStaticRecords.begin(), mStaticRecords.end(),
                [](const StaticRecord &a, const StaticRecord &b) { return a.renderable < b.renderable; });
      mStaticBvh.buildFromInput(worldTris);
      mBuiltStatic = true;
    }

    void clearDynamic() { mDynamic.clear(); }

    void addDynamic(const FlatBvh *blas, const glm::mat4 &model, const primitive::Aabb &worldAabb, bool faceCulling,
                    bool invertFrontFace) {
      if (!blas || blas->empty())
        return;
      const float det = glm::determinant(glm::mat3(model));
      if (std::abs(det) < 1e-12f)
        return;
      const glm::mat4 inv = glm::inverse(model);
      DynamicInstance inst;
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c)
          inst.invM[r * 4 + c] = inv[c][r];
      for (int a = 0; a < 3; ++a) {
        inst.bmin[a] = worldAabb.mBounds[0][a];
        inst.bmax[a] = worldAabb.mBounds[1][a];
      }
      inst.blas = blas;
      inst.faceCulling = faceCulling ? 1 : 0;
      inst.flipWinding = (invertFrontFace != (det < 0.0f)) ? 1 : 0;
      mDynamic.push_back(inst);
    }

    void traceBatch(const float origin[3], const float rot3x3[9], const float *localDirX, const float *localDirY,
                    const float *localDirZ, int rayCount, float nearRange, float minRange, float maxRange,
                    float rangeResolution, float *outRanges) const {
      const float r00 = rot3x3[0], r01 = rot3x3[1], r02 = rot3x3[2];
      const float r10 = rot3x3[3], r11 = rot3x3[4], r12 = rot3x3[5];
      const float r20 = rot3x3[6], r21 = rot3x3[7], r22 = rot3x3[8];
      const bool quantize = (rangeResolution > 0.0f);
      const float invRes = quantize ? (1.0f / rangeResolution) : 0.0f;

      // Pre-transform ray origin into each dynamic instance's object space once per scan
      const size_t nDyn = mDynamic.size();
      std::vector<float> dynOrig(nDyn * 3);
      for (size_t di = 0; di < nDyn; ++di) {
        const float *m = mDynamic[di].invM;
        dynOrig[di * 3 + 0] = m[0] * origin[0] + m[1] * origin[1] + m[2] * origin[2] + m[3];
        dynOrig[di * 3 + 1] = m[4] * origin[0] + m[5] * origin[1] + m[6] * origin[2] + m[7];
        dynOrig[di * 3 + 2] = m[8] * origin[0] + m[9] * origin[1] + m[10] * origin[2] + m[11];
      }

      auto runRange = [&](int beg, int end) {
        int i = beg;
#if defined(__AVX2__) && defined(__FMA__)
        const __m256 ox = _mm256_set1_ps(origin[0]);
        const __m256 oy = _mm256_set1_ps(origin[1]);
        const __m256 oz = _mm256_set1_ps(origin[2]);
        const __m256 tNearV = _mm256_set1_ps(nearRange);
        for (; i + 8 <= end; i += 8) {
          alignas(32) float wx[8], wy[8], wz[8], tBest[8];
          for (int k = 0; k < 8; ++k) {
            const float lx = localDirX[i + k], ly = localDirY[i + k], lz = localDirZ[i + k];
            wx[k] = r00 * lx + r01 * ly + r02 * lz;
            wy[k] = r10 * lx + r11 * ly + r12 * lz;
            wz[k] = r20 * lx + r21 * ly + r22 * lz;
            tBest[k] = maxRange;
          }
          // 1. Static world BVH (single flat SAH BVH, 8-ray AVX2 packet!)
          tracePacket8Bvh(mStaticBvh, origin, wx, wy, wz, nearRange, tBest, false, 0, 0);

          // 2. Dynamic instances (pre-filtered to within maxRange of sensor)
          if (nDyn > 0) {
            alignas(32) float ixArr[8], iyArr[8], izArr[8];
            for (int k = 0; k < 8; ++k) {
              ixArr[k] = std::abs(wx[k]) > 1e-12f ? (1.0f / wx[k]) : (wx[k] >= 0.0f ? 1e12f : -1e12f);
              iyArr[k] = std::abs(wy[k]) > 1e-12f ? (1.0f / wy[k]) : (wy[k] >= 0.0f ? 1e12f : -1e12f);
              izArr[k] = std::abs(wz[k]) > 1e-12f ? (1.0f / wz[k]) : (wz[k] >= 0.0f ? 1e12f : -1e12f);
            }
            const __m256 ix = _mm256_load_ps(ixArr);
            const __m256 iy = _mm256_load_ps(iyArr);
            const __m256 iz = _mm256_load_ps(izArr);
            float tmpT;
            for (size_t di = 0; di < nDyn; ++di) {
              const DynamicInstance &in = mDynamic[di];
              if (!packetBoxHitMask(in.bmin, in.bmax, ox, oy, oz, ix, iy, iz, tNearV, _mm256_load_ps(tBest), tmpT))
                continue;
              const float *m = in.invM;
              alignas(32) float ldx[8], ldy[8], ldz[8];
              for (int k = 0; k < 8; ++k) {
                ldx[k] = m[0] * wx[k] + m[1] * wy[k] + m[2] * wz[k];
                ldy[k] = m[4] * wx[k] + m[5] * wy[k] + m[6] * wz[k];
                ldz[k] = m[8] * wx[k] + m[9] * wy[k] + m[10] * wz[k];
              }
              tracePacket8Bvh(*in.blas, &dynOrig[di * 3], ldx, ldy, ldz, nearRange, tBest, true, in.faceCulling,
                              in.flipWinding);
            }
          }

          for (int k = 0; k < 8; ++k) {
            float d = tBest[k];
            if (d < minRange || d >= maxRange)
              d = INFINITY;
            else if (quantize) {
              d = std::floor(d * invRes + 0.5f) * rangeResolution;
              if (d < minRange || d >= maxRange)
                d = INFINITY;
            }
            outRanges[i + k] = d;
          }
        }
#endif
        for (; i < end; ++i) {
          const float lx = localDirX[i], ly = localDirY[i], lz = localDirZ[i];
          const float wd[3] = {
            r00 * lx + r01 * ly + r02 * lz,
            r10 * lx + r11 * ly + r12 * lz,
            r20 * lx + r21 * ly + r22 * lz,
          };
          float tBest = maxRange;
          traceScalarBvh(mStaticBvh, origin, wd, nearRange, tBest, false, 0, 0);
          if (nDyn > 0) {
            const float invD[3] = {
              std::abs(wd[0]) > 1e-12f ? (1.0f / wd[0]) : (wd[0] >= 0.0f ? 1e12f : -1e12f),
              std::abs(wd[1]) > 1e-12f ? (1.0f / wd[1]) : (wd[1] >= 0.0f ? 1e12f : -1e12f),
              std::abs(wd[2]) > 1e-12f ? (1.0f / wd[2]) : (wd[2] >= 0.0f ? 1e12f : -1e12f),
            };
            for (size_t di = 0; di < nDyn; ++di) {
              const DynamicInstance &in = mDynamic[di];
              if (rayBoxNear(in.bmin, in.bmax, origin, invD, nearRange, tBest) >= tBest)
                continue;
              const float *m = in.invM;
              const float ld[3] = {
                m[0] * wd[0] + m[1] * wd[1] + m[2] * wd[2],
                m[4] * wd[0] + m[5] * wd[1] + m[6] * wd[2],
                m[8] * wd[0] + m[9] * wd[1] + m[10] * wd[2],
              };
              traceScalarBvh(*in.blas, &dynOrig[di * 3], ld, nearRange, tBest, true, in.faceCulling, in.flipWinding);
            }
          }
          float d = tBest;
          if (d < minRange || d >= maxRange)
            d = INFINITY;
          else if (quantize) {
            d = std::floor(d * invRes + 0.5f) * rangeResolution;
            if (d < minRange || d >= maxRange)
              d = INFINITY;
          }
          outRanges[i] = d;
        }
      };

      const int hw = static_cast<int>(std::thread::hardware_concurrency());
      const int nThreads = (rayCount >= 4096 && hw >= 2) ? std::min(hw, 4) : 1;
      if (nThreads <= 1) {
        runRange(0, rayCount);
        return;
      }

      // Lazy persistent worker pool (zero threads created when no LiDAR is active)
      static Pool pool(nThreads - 1);
      pool.dispatch(rayCount, runRange);
    }

  private:
    class Pool {
    public:
      explicit Pool(int workers) : mWorkers(workers) {
        mThreads.reserve(workers);
        for (int w = 0; w < workers; ++w)
          mThreads.emplace_back([this] { workerLoop(); });
      }
      ~Pool() {
        {
          std::lock_guard<std::mutex> lk(mMu);
          mStop = true;
          ++mGen;
        }
        mCv.notify_all();
        for (auto &t : mThreads)
          if (t.joinable())
            t.join();
      }

      template <typename Fn>
      void dispatch(int total, Fn &&fn) {
        using F = std::remove_reference_t<Fn>;
        mTotal = total;
        mNext.store(0, std::memory_order_relaxed);
        mFn = &fn;
        mInvoke = [](const void *p, int a, int b) { (*static_cast<const F *>(p))(a, b); };
        mDone.store(0, std::memory_order_relaxed);
        {
          std::lock_guard<std::mutex> lk(mMu);
          ++mGen;
        }
        mCv.notify_all();
        workChunks();
        while (mDone.load(std::memory_order_acquire) < mWorkers)
          std::this_thread::yield();
      }

    private:
      void workChunks() {
        constexpr int kChunk = 1024;
        for (;;) {
          const int beg = mNext.fetch_add(kChunk, std::memory_order_relaxed);
          if (beg >= mTotal)
            break;
          const int end = std::min(beg + kChunk, mTotal);
          mInvoke(mFn, beg, end);
        }
      }
      void workerLoop() {
        uint64_t seen = 0;
        for (;;) {
          {
            std::unique_lock<std::mutex> lk(mMu);
            mCv.wait(lk, [&] { return mGen != seen || mStop; });
            if (mStop)
              return;
            seen = mGen;
          }
          workChunks();
          mDone.fetch_add(1, std::memory_order_release);
        }
      }

      int mWorkers = 0;
      std::vector<std::thread> mThreads;
      std::mutex mMu;
      std::condition_variable mCv;
      uint64_t mGen = 0;
      bool mStop = false;
      int mTotal = 0;
      std::atomic<int> mNext{0};
      std::atomic<int> mDone{0};
      const void *mFn = nullptr;
      void (*mInvoke)(const void *, int, int) = nullptr;
    };

    FlatBvh mStaticBvh;
    std::vector<StaticRecord> mStaticRecords;
    std::vector<const void *> mDynamicKeys;
    std::vector<DynamicInstance> mDynamic;
    bool mBuiltStatic = false;
  };

}  // namespace wren

#endif  // LIDAR_RAYCASTER_HPP
