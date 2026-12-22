#pragma once
// RANSAC ground-plane segmentation (Fischler & Bolles, 1981), with a
// least-squares refit on the inlier set. The refit uses the covariance
// matrix's smallest eigenvector (total least squares), computed with a
// small Jacobi eigensolver for symmetric 3x3 matrices -- no Eigen needed.
#include <cstddef>
#include <cstdint>
#include <vector>
#include "point.hpp"

namespace lpf {

struct Plane {
  Point normal{0, 0, 1};  // unit length, oriented so normal.z >= 0
  double d = 0.0;         // normal . p + d = 0
  double distance(const Point& p) const {
    return std::abs(dot(normal, p) + d);
  }
};

// Exact plane through 3 points; returns false if they are (near-)collinear.
bool plane_from_3_points(const Point& a, const Point& b, const Point& c,
                         Plane& out);

// Total-least-squares plane fit over a point set (centroid + smallest
// covariance eigenvector). Returns false for < 3 points.
bool fit_plane_least_squares(const Cloud& cloud, Plane& out);

struct RansacParams {
  int iterations = 300;
  double distance_threshold = 0.08;  // metres
  std::uint32_t seed = 7;
  bool refit = true;  // refit on inliers, then re-select inliers once
};

struct RansacResult {
  Plane plane;
  std::vector<std::size_t> inlier_indices;   // ground
  std::vector<std::size_t> outlier_indices;  // non-ground
  int iterations_run = 0;
};

RansacResult ransac_plane(const Cloud& cloud, const RansacParams& params);

}  // namespace lpf
