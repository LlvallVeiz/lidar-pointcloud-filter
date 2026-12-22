#pragma once
// End-to-end pipeline: voxel downsample -> statistical outlier removal ->
// (optional radius outlier removal) -> RANSAC ground segmentation ->
// Euclidean clustering of the non-ground points, with per-stage statistics.
#include <cstddef>
#include <string>
#include <vector>
#include "clustering.hpp"
#include "filters.hpp"
#include "point.hpp"
#include "ransac.hpp"

namespace lpf {

struct PipelineParams {
  double voxel_leaf = 0.15;
  int sor_k = 12;
  double sor_std_mul = 1.0;
  bool use_ror = false;
  double ror_radius = 0.4;
  int ror_min_neighbors = 3;
  RansacParams ransac;
  double cluster_tolerance = 0.45;
  std::size_t min_cluster_size = 20;
};

struct PipelineResult {
  std::size_t input_points = 0;
  std::size_t after_voxel = 0;
  std::size_t sor_removed = 0;
  std::size_t ror_removed = 0;
  double sor_threshold = 0.0;
  Plane ground_plane;
  Cloud ground;
  Cloud non_ground;
  Cloud removed;  // SOR (+ ROR) rejects, for visualisation
  std::vector<Cluster> clusters;
  std::size_t clustered_points = 0;
  // Ground-truth scoring, only meaningful when input points are labelled
  // (synthetic scene). -1 when unlabelled.
  double ground_precision = -1.0;
  double ground_recall = -1.0;
  double elapsed_ms = 0.0;
};

PipelineResult run_pipeline(const Cloud& input, const PipelineParams& params);

// Human-readable stage-by-stage report (the exact text the CLI prints).
std::string format_report(const PipelineResult& r, const PipelineParams& p);

}  // namespace lpf
