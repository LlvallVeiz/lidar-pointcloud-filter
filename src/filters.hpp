#pragma once
// Downsampling and outlier-removal filters, implemented from scratch
// following the classic PCL formulations (Rusu & Cousins, 2011):
//  - voxel grid: one centroid per occupied voxel
//  - statistical outlier removal (SOR): drop points whose mean distance to
//    their k nearest neighbours exceeds global mean + std_mul * stddev
//  - radius outlier removal (ROR): drop points with too few neighbours
//    inside a search radius
#include <cstddef>
#include <vector>
#include "point.hpp"

namespace lpf {

// One centroid per occupied voxel of side `leaf`. The centroid inherits the
// majority ground-truth label of its voxel (kUnknown if unlabelled).
Cloud voxel_downsample(const Cloud& cloud, double leaf);

struct SorResult {
  Cloud kept;
  Cloud removed;
  double global_mean = 0.0;    // mean of per-point mean kNN distances
  double global_stddev = 0.0;
  double threshold = 0.0;      // global_mean + std_mul * global_stddev
};

// Brute-force kNN (O(n^2)): fine for the tens of thousands of points this
// tool targets after voxel downsampling, and exact (no kd-tree approx).
SorResult statistical_outlier_removal(const Cloud& cloud, int k,
                                      double std_mul);

struct RorResult {
  Cloud kept;
  Cloud removed;
};

RorResult radius_outlier_removal(const Cloud& cloud, double radius,
                                 int min_neighbors);

}  // namespace lpf
