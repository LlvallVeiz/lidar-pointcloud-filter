#pragma once
// Core point type and small vector helpers. No external dependencies.
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace lpf {

// Ground-truth / semantic labels used by the synthetic scene generator.
// Real input files simply carry kUnknown.
enum Label : int { kUnknown = -1, kGround = 0, kObject = 1, kNoise = 2 };

struct Point {
  double x = 0.0, y = 0.0, z = 0.0;
  int label = kUnknown;
  Point() = default;
  Point(double x_, double y_, double z_, int label_ = kUnknown)
      : x(x_), y(y_), z(z_), label(label_) {}
  Point operator+(const Point& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Point operator-(const Point& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Point operator*(double s) const { return {x * s, y * s, z * s}; }
};

using Cloud = std::vector<Point>;

inline double dot(const Point& a, const Point& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Point cross(const Point& a, const Point& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(const Point& a) { return std::sqrt(dot(a, a)); }
inline double dist2(const Point& a, const Point& b) {
  const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
  return dx * dx + dy * dy + dz * dz;
}
inline double dist(const Point& a, const Point& b) { return std::sqrt(dist2(a, b)); }

struct Bounds {
  Point min{std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
            std::numeric_limits<double>::max()};
  Point max{-std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(),
            -std::numeric_limits<double>::max()};
  bool empty = true;
};

inline Bounds compute_bounds(const Cloud& cloud) {
  Bounds b;
  for (const Point& p : cloud) {
    b.empty = false;
    if (p.x < b.min.x) b.min.x = p.x;
    if (p.y < b.min.y) b.min.y = p.y;
    if (p.z < b.min.z) b.min.z = p.z;
    if (p.x > b.max.x) b.max.x = p.x;
    if (p.y > b.max.y) b.max.y = p.y;
    if (p.z > b.max.z) b.max.z = p.z;
  }
  return b;
}

inline Point centroid(const Cloud& cloud) {
  Point c;
  if (cloud.empty()) return c;
  for (const Point& p : cloud) { c.x += p.x; c.y += p.y; c.z += p.z; }
  const double inv = 1.0 / static_cast<double>(cloud.size());
  return {c.x * inv, c.y * inv, c.z * inv};
}

}  // namespace lpf
