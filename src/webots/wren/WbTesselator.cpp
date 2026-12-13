// Copyright 1996-2024 Cyberbotics Ltd. (Ironlark zero-GLU ear-clipping tesselator)
//
// Licensed under the Apache License, Version 2.0 (the "License");

#include "WbTesselator.hpp"

#include "WbVector3.hpp"

#include <cassert>
#include <cmath>
#include <vector>

namespace {
struct Pt2 {
  double x, y;
};

static inline double cross2(const Pt2 &a, const Pt2 &b, const Pt2 &c) {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

static inline bool pointInTri(const Pt2 &p, const Pt2 &a, const Pt2 &b, const Pt2 &c) {
  const double c1 = cross2(a, b, p);
  const double c2 = cross2(b, c, p);
  const double c3 = cross2(c, a, p);
  return c1 >= -1e-12 && c2 >= -1e-12 && c3 >= -1e-12;
}
}  // namespace

QString WbTesselator::tesselate(const QList<QVector<int>> &indexes, const QList<WbVector3> &vertices,
                                QList<QVector<int>> &results) {
  results.clear();
  const int n = indexes.size();
  assert(n == vertices.size());
  if (n < 3)
    return QString();

  results.reserve(3 * (n - 2));
  if (n == 3) {
    results.append(indexes[0]);
    results.append(indexes[1]);
    results.append(indexes[2]);
    return QString();
  }

  // Compute Newell polygon normal to project onto best 2D plane.
  double nx = 0.0, ny = 0.0, nz = 0.0;
  for (int i = 0; i < n; ++i) {
    const WbVector3 &a = vertices[i];
    const WbVector3 &b = vertices[(i + 1) % n];
    nx += (a.y() - b.y()) * (a.z() + b.z());
    ny += (a.z() - b.z()) * (a.x() + b.x());
    nz += (a.x() - b.x()) * (a.y() + b.y());
  }
  const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
  if (nlen < 1e-15) {
    for (int i = 1; i + 1 < n; ++i) {
      results.append(indexes[0]);
      results.append(indexes[i]);
      results.append(indexes[i + 1]);
    }
    return QString();
  }
  nx /= nlen;
  ny /= nlen;
  nz /= nlen;

  // Orthonormal tangent basis (ux,uy,uz), (vx,vy,vz).
  double ux, uy, uz;
  if (std::fabs(nx) < 0.9) {
    ux = 0.0;
    uy = -nz;
    uz = ny;
  } else {
    ux = nz;
    uy = 0.0;
    uz = -nx;
  }
  const double ulen = std::sqrt(ux * ux + uy * uy + uz * uz);
  ux /= ulen;
  uy /= ulen;
  uz /= ulen;
  const double vx = ny * uz - nz * uy;
  const double vy = nz * ux - nx * uz;
  const double vz = nx * uy - ny * ux;

  std::vector<Pt2> pts(n);
  for (int i = 0; i < n; ++i) {
    const WbVector3 &w = vertices[i];
    pts[i] = {w.x() * ux + w.y() * uy + w.z() * uz, w.x() * vx + w.y() * vy + w.z() * vz};
  }

  double area2 = 0.0;
  for (int i = 0; i < n; ++i) {
    const Pt2 &a = pts[i];
    const Pt2 &b = pts[(i + 1) % n];
    area2 += a.x * b.y - b.x * a.y;
  }
  const double sign = (area2 < 0.0) ? -1.0 : 1.0;

  std::vector<int> poly(n);
  for (int i = 0; i < n; ++i)
    poly[i] = i;

  int guard = n * n;
  while (poly.size() > 3 && guard-- > 0) {
    const int m = static_cast<int>(poly.size());
    bool clipped = false;
    for (int i = 0; i < m; ++i) {
      const int ia = poly[(i + m - 1) % m];
      const int ib = poly[i];
      const int ic = poly[(i + 1) % m];
      const Pt2 a = {pts[ia].x, pts[ia].y * sign};
      const Pt2 b = {pts[ib].x, pts[ib].y * sign};
      const Pt2 c = {pts[ic].x, pts[ic].y * sign};
      if (cross2(a, b, c) <= 1e-12)
        continue;
      bool contains = false;
      for (int j = 0; j < m; ++j) {
        const int idx = poly[j];
        if (idx == ia || idx == ib || idx == ic)
          continue;
        const Pt2 p = {pts[idx].x, pts[idx].y * sign};
        if (pointInTri(p, a, b, c)) {
          contains = true;
          break;
        }
      }
      if (!contains) {
        results.append(indexes[ia]);
        results.append(indexes[ib]);
        results.append(indexes[ic]);
        poly.erase(poly.begin() + i);
        clipped = true;
        break;
      }
    }
    if (!clipped) {
      // Degenerate/collinear fallback: clip the first vertex cleanly to guarantee progress.
      results.append(indexes[poly[0]]);
      results.append(indexes[poly[1]]);
      results.append(indexes[poly[2]]);
      poly.erase(poly.begin() + 1);
    }
  }
  if (poly.size() == 3) {
    results.append(indexes[poly[0]]);
    results.append(indexes[poly[1]]);
    results.append(indexes[poly[2]]);
  }
  return QString();
}
