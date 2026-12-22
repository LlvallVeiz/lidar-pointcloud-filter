#include "clustering.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace lpf {
namespace {

struct CellKey {
  long long ix, iy, iz;
  bool operator==(const CellKey& o) const {
    return ix == o.ix && iy == o.iy && iz == o.iz;
  }
};
struct CellKeyHash {
  std::size_t operator()(const CellKey& k) const {
    std::size_t h = 1469598103934665603ull;
    for (long long v : {k.ix, k.iy, k.iz}) {
      h ^= static_cast<std::size_t>(v + 0x9e3779b97f4a7c15ull);
      h *= 1099511628211ull;
    }
    return h;
  }
};

}  // namespace

std::vector<Cluster> euclidean_clustering(const Cloud& cloud, double tolerance,
                                          std::size_t min_size,
                                          std::size_t max_size) {
  if (tolerance <= 0.0) throw std::runtime_error("tolerance must be > 0");
  const std::size_t n = cloud.size();
  const double tol2 = tolerance * tolerance;

  auto cell_of = [&](const Point& p) {
    return CellKey{static_cast<long long>(std::floor(p.x / tolerance)),
                   static_cast<long long>(std::floor(p.y / tolerance)),
                   static_cast<long long>(std::floor(p.z / tolerance))};
  };
  std::unordered_map<CellKey, std::vector<std::size_t>, CellKeyHash> grid;
  grid.reserve(n * 2);
  for (std::size_t i = 0; i < n; ++i) grid[cell_of(cloud[i])].push_back(i);

  std::vector<bool> visited(n, false);
  std::vector<Cluster> clusters;
  std::queue<std::size_t> frontier;
  for (std::size_t start = 0; start < n; ++start) {
    if (visited[start]) continue;
    Cluster cluster;
    visited[start] = true;
    frontier.push(start);
    while (!frontier.empty()) {
      const std::size_t cur = frontier.front();
      frontier.pop();
      cluster.indices.push_back(cur);
      const CellKey cell = cell_of(cloud[cur]);
      for (long long dx = -1; dx <= 1; ++dx)
        for (long long dy = -1; dy <= 1; ++dy)
          for (long long dz = -1; dz <= 1; ++dz) {
            auto it = grid.find(CellKey{cell.ix + dx, cell.iy + dy,
                                        cell.iz + dz});
            if (it == grid.end()) continue;
            for (std::size_t nb : it->second) {
              if (visited[nb]) continue;
              if (dist2(cloud[cur], cloud[nb]) <= tol2) {
                visited[nb] = true;
                frontier.push(nb);
              }
            }
          }
    }
    if (cluster.indices.size() >= min_size &&
        (max_size == 0 || cluster.indices.size() <= max_size)) {
      Cloud pts;
      pts.reserve(cluster.indices.size());
      for (std::size_t idx : cluster.indices) pts.push_back(cloud[idx]);
      cluster.centroid = centroid(pts);
      cluster.bounds = compute_bounds(pts);
      clusters.push_back(std::move(cluster));
    }
  }
  std::sort(clusters.begin(), clusters.end(),
            [](const Cluster& a, const Cluster& b) {
              return a.indices.size() > b.indices.size();
            });
  return clusters;
}

}  // namespace lpf
