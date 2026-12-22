#include "ransac.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <random>

namespace lpf {
namespace {

void orient_up(Plane& p) {
  if (p.normal.z < 0.0) {
    p.normal = p.normal * -1.0;
    p.d = -p.d;
  }
}

// Smallest-eigenvalue eigenvector of a symmetric 3x3 matrix via cyclic
// Jacobi rotations. Deterministic and plenty accurate for plane fitting.
Point smallest_eigenvector(const std::array<std::array<double, 3>, 3>& m_in) {
  auto a = m_in;
  std::array<std::array<double, 3>, 3> v = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  for (int sweep = 0; sweep < 50; ++sweep) {
    const double off = std::sqrt(a[0][1] * a[0][1] + a[0][2] * a[0][2] +
                                 a[1][2] * a[1][2]);
    if (off < 1e-12) break;
    for (int p = 0; p < 2; ++p) {
      for (int q = p + 1; q < 3; ++q) {
        if (std::abs(a[p][q]) < 1e-15) continue;
        const double theta = 0.5 * std::atan2(2.0 * a[p][q], a[q][q] - a[p][p]);
        const double c = std::cos(theta), s = std::sin(theta);
        for (int k = 0; k < 3; ++k) {
          const double akp = a[k][p], akq = a[k][q];
          a[k][p] = c * akp - s * akq;
          a[k][q] = s * akp + c * akq;
        }
        for (int k = 0; k < 3; ++k) {
          const double apk = a[p][k], aqk = a[q][k];
          a[p][k] = c * apk - s * aqk;
          a[q][k] = s * apk + c * aqk;
        }
        for (int k = 0; k < 3; ++k) {
          const double vkp = v[k][p], vkq = v[k][q];
          v[k][p] = c * vkp - s * vkq;
          v[k][q] = s * vkp + c * vkq;
        }
      }
    }
  }
  int smallest = 0;
  for (int i = 1; i < 3; ++i)
    if (a[i][i] < a[smallest][smallest]) smallest = i;
  Point vec{v[0][smallest], v[1][smallest], v[2][smallest]};
  const double len = norm(vec);
  return len > 0.0 ? vec * (1.0 / len) : Point{0, 0, 1};
}

std::vector<std::size_t> select_inliers(const Cloud& cloud, const Plane& plane,
                                        double threshold) {
  std::vector<std::size_t> inliers;
  for (std::size_t i = 0; i < cloud.size(); ++i)
    if (plane.distance(cloud[i]) <= threshold) inliers.push_back(i);
  return inliers;
}

}  // namespace

bool plane_from_3_points(const Point& a, const Point& b, const Point& c,
                         Plane& out) {
  const Point n = cross(b - a, c - a);
  const double len = norm(n);
  if (len < 1e-9) return false;  // collinear sample
  out.normal = n * (1.0 / len);
  out.d = -dot(out.normal, a);
  orient_up(out);
  return true;
}

bool fit_plane_least_squares(const Cloud& cloud, Plane& out) {
  if (cloud.size() < 3) return false;
  const Point c = centroid(cloud);
  std::array<std::array<double, 3>, 3> cov{};
  for (const Point& p : cloud) {
    const double dx = p.x - c.x, dy = p.y - c.y, dz = p.z - c.z;
    cov[0][0] += dx * dx; cov[0][1] += dx * dy; cov[0][2] += dx * dz;
    cov[1][0] += dy * dx; cov[1][1] += dy * dy; cov[1][2] += dy * dz;
    cov[2][0] += dz * dx; cov[2][1] += dz * dy; cov[2][2] += dz * dz;
  }
  out.normal = smallest_eigenvector(cov);
  out.d = -dot(out.normal, c);
  orient_up(out);
  return true;
}

RansacResult ransac_plane(const Cloud& cloud, const RansacParams& params) {
  RansacResult result;
  const std::size_t n = cloud.size();
  if (n < 3) {
    for (std::size_t i = 0; i < n; ++i) result.outlier_indices.push_back(i);
    return result;
  }
  std::mt19937 rng(params.seed);
  std::uniform_int_distribution<std::size_t> pick(0, n - 1);

  Plane best_plane;
  std::vector<std::size_t> best_inliers;
  for (int iter = 0; iter < params.iterations; ++iter) {
    ++result.iterations_run;
    const std::size_t i = pick(rng);
    std::size_t j = pick(rng), k = pick(rng);
    if (j == i || k == i || k == j) continue;
    Plane candidate;
    if (!plane_from_3_points(cloud[i], cloud[j], cloud[k], candidate))
      continue;
    // A ground plane should be roughly horizontal; reject steep samples
    // (e.g. three points on a wall) before scoring them.
    if (std::abs(candidate.normal.z) < 0.7) continue;
    std::vector<std::size_t> inliers =
        select_inliers(cloud, candidate, params.distance_threshold);
    if (inliers.size() > best_inliers.size()) {
      best_inliers = std::move(inliers);
      best_plane = candidate;
    }
  }

  if (params.refit && best_inliers.size() >= 3) {
    Cloud inlier_cloud;
    inlier_cloud.reserve(best_inliers.size());
    for (std::size_t idx : best_inliers) inlier_cloud.push_back(cloud[idx]);
    Plane refit;
    if (fit_plane_least_squares(inlier_cloud, refit)) {
      best_plane = refit;
      best_inliers = select_inliers(cloud, best_plane,
                                    params.distance_threshold);
    }
  }

  result.plane = best_plane;
  result.inlier_indices = best_inliers;
  std::vector<bool> is_inlier(n, false);
  for (std::size_t idx : best_inliers) is_inlier[idx] = true;
  for (std::size_t i = 0; i < n; ++i)
    if (!is_inlier[i]) result.outlier_indices.push_back(i);
  return result;
}

}  // namespace lpf
