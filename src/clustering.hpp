#pragma once
// Euclidean clustering of the non-ground points: connected components under
// a distance tolerance, accelerated with a uniform grid hash so neighbour
// lookup only checks the 27 adjacent cells (the same idea PCL's
// EuclideanClusterExtraction uses with a kd-tree, here dependency-free).
#include <cstddef>
#include <vector>
#include "point.hpp"

namespace lpf {

struct Cluster {
  std::vector<std::size_t> indices;  // into the input cloud
  Point centroid;
  Bounds bounds;
};

// Clusters sorted by size, largest first. Clusters smaller than min_size
// (or larger than max_size, if > 0) are dropped.
std::vector<Cluster> euclidean_clustering(const Cloud& cloud, double tolerance,
                                          std::size_t min_size,
                                          std::size_t max_size = 0);

}  // namespace lpf
