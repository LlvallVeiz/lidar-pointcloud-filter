#include "filters.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace lpf {
namespace {

struct VoxelKey {
  long long ix, iy, iz;
  bool operator==(const VoxelKey& o) const {
    return ix == o.ix && iy == o.iy && iz == o.iz;
  }
};
struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& k) const {
    // FNV-1a style mixing of the three cell indices.
    std::size_t h = 1469598103934665603ull;
    for (long long v : {k.ix, k.iy, k.iz}) {
      h ^= static_cast<std::size_t>(v + 0x9e3779b97f4a7c15ull);
      h *= 1099511628211ull;
    }
    return h;
  }
};

}  // namespace

Cloud voxel_downsample(const Cloud& cloud, double leaf) {
  if (leaf <= 0.0) throw std::runtime_error("voxel leaf size must be > 0");
  struct Accum {
    double sx = 0, sy = 0, sz = 0;
    int count = 0;
    std::array<int, 3> label_votes{0, 0, 0};
  };
  std::unordered_map<VoxelKey, Accum, VoxelKeyHash> voxels;
  voxels.reserve(cloud.size() * 2);
  std::vector<VoxelKey> order;  // first-seen order => deterministic output
  order.reserve(cloud.size());
  for (const Point& p : cloud) {
    const VoxelKey key{static_cast<long long>(std::floor(p.x / leaf)),
                       static_cast<long long>(std::floor(p.y / leaf)),
                       static_cast<long long>(std::floor(p.z / leaf))};
    auto [it, inserted] = voxels.try_emplace(key);
    if (inserted) order.push_back(key);
    Accum& a = it->second;
    a.sx += p.x; a.sy += p.y; a.sz += p.z; ++a.count;
    if (p.label >= 0 && p.label < 3) ++a.label_votes[static_cast<std::size_t>(p.label)];
  }
  Cloud out;
  out.reserve(order.size());
  for (const VoxelKey& key : order) {
    const Accum& a = voxels[key];
    const double inv = 1.0 / a.count;
    int label = kUnknown, best = 0;
    for (int l = 0; l < 3; ++l)
      if (a.label_votes[static_cast<std::size_t>(l)] > best) {
        best = a.label_votes[static_cast<std::size_t>(l)];
        label = l;
      }
    out.emplace_back(a.sx * inv, a.sy * inv, a.sz * inv, label);
  }
  return out;
}

SorResult statistical_outlier_removal(const Cloud& cloud, int k,
                                      double std_mul) {
  SorResult result;
  const std::size_t n = cloud.size();
  if (n == 0 || k <= 0) { result.kept = cloud; return result; }
  const std::size_t kk = std::min<std::size_t>(static_cast<std::size_t>(k), n - 1);

  // Per-point mean distance to its kk nearest neighbours.
  std::vector<double> mean_dist(n, 0.0);
  std::vector<double> dists;
  dists.reserve(n - 1);
  for (std::size_t i = 0; i < n; ++i) {
    dists.clear();
    // Squared distances order identically; sqrt only the kk winners.
    for (std::size_t j = 0; j < n; ++j)
      if (j != i) dists.push_back(dist2(cloud[i], cloud[j]));
    std::nth_element(dists.begin(),
                     dists.begin() + static_cast<std::ptrdiff_t>(kk - 1),
                     dists.end());
    double sum = 0.0;
    for (std::size_t t = 0; t < kk; ++t) sum += std::sqrt(dists[t]);
    mean_dist[i] = sum / static_cast<double>(kk);
  }

  double mean = 0.0;
  for (double d : mean_dist) mean += d;
  mean /= static_cast<double>(n);
  double var = 0.0;
  for (double d : mean_dist) var += (d - mean) * (d - mean);
  var /= static_cast<double>(n);
  const double stddev = std::sqrt(var);

  result.global_mean = mean;
  result.global_stddev = stddev;
  result.threshold = mean + std_mul * stddev;
  for (std::size_t i = 0; i < n; ++i)
    (mean_dist[i] <= result.threshold ? result.kept : result.removed)
        .push_back(cloud[i]);
  return result;
}

RorResult radius_outlier_removal(const Cloud& cloud, double radius,
                                 int min_neighbors) {
  if (radius <= 0.0) throw std::runtime_error("radius must be > 0");
  RorResult result;
  const double r2 = radius * radius;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    int neighbors = 0;
    for (std::size_t j = 0; j < cloud.size() && neighbors < min_neighbors; ++j)
      if (j != i && dist2(cloud[i], cloud[j]) <= r2) ++neighbors;
    (neighbors >= min_neighbors ? result.kept : result.removed)
        .push_back(cloud[i]);
  }
  return result;
}

}  // namespace lpf
