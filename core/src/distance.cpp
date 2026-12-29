// Signed distance between rounded boxes.
//
// The box cores are measured exactly: closed form for segments, GJK when
// separated, and the separating-axis test for penetration depth (the Minkowski
// difference of two boxes is a zonotope whose facet normals are the SAT axes).
// The rounding radii are then subtracted.
#include <algorithm>
#include <array>
#include <cmath>

#include "trajopt/model.hpp"

namespace trajopt {
namespace {

struct Box {
  Vec3 c;
  Mat3 R;
  Vec3 h;
  // Furthest point along d; centred on edges/faces perpendicular to d.
  Vec3 support(const Vec3& d) const {
    Vec3 local = R.transpose() * d;
    const double eps = 1e-9 * d.norm();
    for (int i = 0; i < 3; ++i) {
      local[i] = local[i] > eps ? h[i] : (local[i] < -eps ? -h[i] : 0.0);
    }
    return c + R * local;
  }
  double extent(const Vec3& d) const { return (R.transpose() * d).cwiseAbs().dot(h); }
  int dims() const { return (h.array() > 0).count(); }
};

void closestSegments(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2, Vec3& c1,
                     Vec3& c2) {
  const Vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  const double a = d1.squaredNorm(), e = d2.squaredNorm(), f = d2.dot(r);
  constexpr double eps = 1e-14;
  double s = 0, t = 0;
  if (a <= eps && e <= eps) {
    // both points
  } else if (a <= eps) {
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1.dot(r);
    if (e <= eps) {
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = d1.dot(d2), den = a * e - b * b;
      s = den > 1e-12 * a * e ? std::clamp((b * f - c * e) / den, 0.0, 1.0) : 0.5;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1) {
        t = 1;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }
  c1 = p1 + s * d1;
  c2 = p2 + t * d2;
}

struct Vertex {
  Vec3 w, a, b;  // w = a - b
};

// Point of the simplex closest to the origin. Tries every sub-simplex, which is
// at most 15 tiny solves and avoids the usual region bookkeeping.
// Reduces the simplex to the supporting vertices. Returns the closest point.
Vec3 reduceSimplex(std::array<Vertex, 4>& s, int& n, std::array<double, 4>& bary) {
  double best = kInf;
  Vec3 best_p = Vec3::Zero();
  int best_mask = 1;
  std::array<double, 4> best_l{};
  for (int mask = 1; mask < (1 << n); ++mask) {
    int idx[4], m = 0;
    for (int i = 0; i < n; ++i) {
      if (mask >> i & 1) {
        idx[m++] = i;
      }
    }
    std::array<double, 4> l{};
    if (m == 1) {
      l[0] = 1;
    } else {
      // Minimize |o + E x|: solve the normal equations of the edge vectors.
      const Vec3& o = s[idx[0]].w;
      const Vec3 e1 = s[idx[1]].w - o;
      const double g11 = e1.squaredNorm(), r1 = -e1.dot(o);
      if (m == 2) {
        if (g11 <= 1e-24) {
          continue;
        }
        l[1] = r1 / g11;
      } else {
        const Vec3 e2 = s[idx[2]].w - o;
        if (m == 3) {
          const double g22 = e2.squaredNorm(), g12 = e1.dot(e2), r2 = -e2.dot(o);
          const double det = g11 * g22 - g12 * g12;
          if (det <= 1e-12 * g11 * g22) {
            continue;  // degenerate; a subset covers it
          }
          l[1] = (g22 * r1 - g12 * r2) / det;
          l[2] = (g11 * r2 - g12 * r1) / det;
        } else {
          const Vec3 e3 = s[idx[3]].w - o;
          const Vec3 n23 = e2.cross(e3);
          const double det = e1.dot(n23);
          if (det * det <= 1e-12 * g11 * e2.squaredNorm() * e3.squaredNorm()) {
            continue;
          }
          l[1] = -o.dot(n23) / det;
          l[2] = -o.dot(e3.cross(e1)) / det;
          l[3] = -o.dot(e1.cross(e2)) / det;
        }
      }
      l[0] = 1 - l[1] - l[2] - l[3];
      if (*std::min_element(l.begin(), l.begin() + m) < 0) {
        continue;
      }
    }
    Vec3 p = Vec3::Zero();
    for (int i = 0; i < m; ++i) {
      p += l[i] * s[idx[i]].w;
    }
    const double d = p.squaredNorm();
    if (d < best) {
      best = d;
      best_p = p;
      best_mask = mask;
      best_l = l;
    }
  }
  int m = 0;
  for (int i = 0; i < n; ++i) {
    if (best_mask >> i & 1) {
      s[m++] = s[i];
    }
  }
  n = m;
  bary = best_l;
  return best_p;
}

// Returns the core distance, 0 if intersecting.
double gjk(const Box& A, const Box& B, Vec3& pa, Vec3& pb) {
  std::array<Vertex, 4> s;
  std::array<double, 4> bary{1, 0, 0, 0};
  int n = 1;
  s[0] = {A.c - B.c, A.c, B.c};
  Vec3 v = s[0].w;
  const double scale2 = std::max(v.squaredNorm(), A.h.squaredNorm() + B.h.squaredNorm());
  for (int iter = 0; iter < 40; ++iter) {
    const double vv = v.squaredNorm();
    if (vv <= 1e-18 * std::max(1.0, scale2)) {
      return 0;
    }
    const Vec3 a = A.support(-v), b = B.support(v);
    const Vec3 w = a - b;
    if (vv - v.dot(w) <= 1e-10 * vv) {
      break;
    }
    bool repeat = false;
    for (int i = 0; i < n; ++i) {
      repeat |= (s[i].w - w).squaredNorm() < 1e-24;
    }
    if (repeat || n == 4) {
      break;
    }
    const auto old = s;
    const auto old_bary = bary;
    const int old_n = n;
    s[n++] = {w, a, b};
    const Vec3 next = reduceSimplex(s, n, bary);
    if (next.squaredNorm() >= vv) {  // no progress at machine precision
      s = old;
      bary = old_bary;
      n = old_n;
      break;
    }
    v = next;
  }
  pa.setZero();
  pb.setZero();
  for (int i = 0; i < n; ++i) {
    pa += bary[i] * s[i].a;
    pb += bary[i] * s[i].b;
  }
  return v.norm();
}

}  // namespace

Shape Shape::sphere(std::string name, const Vec3& center, double radius) {
  Shape s;
  s.name = std::move(name);
  s.pose.p = center;
  s.radius = radius;
  return s;
}

Shape Shape::capsule(std::string name, const Vec3& a, const Vec3& b, double radius) {
  Shape s = sphere(std::move(name), 0.5 * (a + b), radius);
  const Vec3 d = b - a;
  s.half.z() = 0.5 * d.norm();
  if (s.half.z() > 0) {
    s.pose.R = Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(), d).toRotationMatrix();
  }
  return s;
}

Shape Shape::box(std::string name, const Vec3& size, const Pose& pose) {
  Shape s;
  s.name = std::move(name);
  s.half = 0.5 * size;
  s.pose = pose;
  return s;
}

Distance shapeDistance(const Shape& sa, const Pose& Ta, const Shape& sb, const Pose& Tb,
                       double cutoff) {
  const Box A{Ta * sa.pose.p, Ta.R * sa.pose.R, sa.half};
  const Box B{Tb * sb.pose.p, Tb.R * sb.pose.R, sb.half};
  const double radii = sa.radius + sb.radius;
  const Vec3 delta = A.c - B.c;
  Distance out;

  const double sphere_bound = delta.norm() - A.h.norm() - B.h.norm() - radii;
  if (sphere_bound > cutoff) {
    out.value = sphere_bound;
    return out;
  }

  // Separating axes: 0-2 faces of A, 3-5 faces of B, 6-14 edge pairs.
  double sat = -kInf;
  Vec3 sat_n = Vec3::UnitZ();
  int sat_axis = 0;
  for (int k = 0; k < 15; ++k) {
    Vec3 n;
    if (k < 3) {
      n = A.R.col(k);
    } else if (k < 6) {
      n = B.R.col(k - 3);
    } else {
      n = A.R.col((k - 6) / 3).cross(B.R.col((k - 6) % 3));
      const double len = n.norm();
      if (len < 1e-6) {
        continue;
      }
      n /= len;
    }
    double c = n.dot(delta);
    if (c < 0) {
      c = -c;
      n = -n;
    }
    const double sep = c - A.extent(n) - B.extent(n);
    // Prefer face axes on ties so that contact points are well conditioned.
    if (sep > sat + (k < 6 ? 0 : 1e-9)) {
      sat = sep;
      sat_n = n;
      sat_axis = k;
    }
  }
  if (sat - radii > cutoff) {
    out.value = sat - radii;
    return out;
  }

  Vec3 pa, pb;
  double core = 0;
  const int da = A.dims(), db = B.dims();
  if (da <= 1 && db <= 1) {
    const Vec3 ea = A.R * A.h, eb = B.R * B.h;
    closestSegments(A.c - ea, A.c + ea, B.c - eb, B.c + eb, pa, pb);
    core = (pa - pb).norm();
  } else if (sat > 0 || da + db < 4) {
    core = gjk(A, B, pa, pb);
  }

  if (core > 1e-8) {
    out.normal = (pa - pb) / core;
    out.value = core - radii;
  } else {
    // Touching or penetrating cores. Place the witnesses so that a - b is
    // parallel to the normal, which makes the distance gradient exact.
    const double depth = std::min(sat, 0.0);
    out.normal = sat_n;
    if (sat_axis < 3) {
      pb = B.support(sat_n);
      pa = pb + depth * sat_n;
    } else if (sat_axis < 6) {
      pa = A.support(-sat_n);
      pb = pa - depth * sat_n;
    } else {
      const Vec3 ea = A.R.col((sat_axis - 6) / 3) * A.h[(sat_axis - 6) / 3];
      const Vec3 eb = B.R.col((sat_axis - 6) % 3) * B.h[(sat_axis - 6) % 3];
      const Vec3 ca = A.support(-sat_n), cb = B.support(sat_n);
      closestSegments(ca - ea, ca + ea, cb - eb, cb + eb, pa, pb);
    }
    out.value = depth - radii;
  }
  out.point_a = pa - sa.radius * out.normal;
  out.point_b = pb + sb.radius * out.normal;
  return out;
}

}  // namespace trajopt
