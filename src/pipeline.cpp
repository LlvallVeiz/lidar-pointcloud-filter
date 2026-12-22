#include "pipeline.hpp"

#include <chrono>
#include <iomanip>
#include <sstream>

namespace lpf {

PipelineResult run_pipeline(const Cloud& input, const PipelineParams& params) {
  const auto t0 = std::chrono::steady_clock::now();
  PipelineResult r;
  r.input_points = input.size();

  Cloud downsampled = voxel_downsample(input, params.voxel_leaf);
  r.after_voxel = downsampled.size();

  SorResult sor = statistical_outlier_removal(downsampled, params.sor_k,
                                              params.sor_std_mul);
  r.sor_removed = sor.removed.size();
  r.sor_threshold = sor.threshold;
  r.removed = sor.removed;
  Cloud cleaned = std::move(sor.kept);

  if (params.use_ror) {
    RorResult ror = radius_outlier_removal(cleaned, params.ror_radius,
                                           params.ror_min_neighbors);
    r.ror_removed = ror.removed.size();
    r.removed.insert(r.removed.end(), ror.removed.begin(), ror.removed.end());
    cleaned = std::move(ror.kept);
  }

  RansacResult seg = ransac_plane(cleaned, params.ransac);
  r.ground_plane = seg.plane;
  for (std::size_t i : seg.inlier_indices) r.ground.push_back(cleaned[i]);
  for (std::size_t i : seg.outlier_indices) r.non_ground.push_back(cleaned[i]);

  r.clusters = euclidean_clustering(r.non_ground, params.cluster_tolerance,
                                    params.min_cluster_size);
  for (const Cluster& c : r.clusters) r.clustered_points += c.indices.size();

  // Score against ground truth when labels survived the pipeline.
  std::size_t labelled = 0, true_ground_total = 0, true_pos = 0;
  for (const Point& p : cleaned) {
    if (p.label == kUnknown) continue;
    ++labelled;
    if (p.label == kGround) ++true_ground_total;
  }
  for (const Point& p : r.ground)
    if (p.label == kGround) ++true_pos;
  if (labelled > 0 && !r.ground.empty() && true_ground_total > 0) {
    r.ground_precision =
        static_cast<double>(true_pos) / static_cast<double>(r.ground.size());
    r.ground_recall =
        static_cast<double>(true_pos) / static_cast<double>(true_ground_total);
  }

  const auto t1 = std::chrono::steady_clock::now();
  r.elapsed_ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();
  return r;
}

std::string format_report(const PipelineResult& r, const PipelineParams& p) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(3);
  out << "input points        : " << r.input_points << '\n';
  out << "after voxel (" << p.voxel_leaf << " m) : " << r.after_voxel << '\n';
  out << "SOR removed         : " << r.sor_removed << "  (k=" << p.sor_k
      << ", std_mul=" << std::setprecision(2) << p.sor_std_mul
      << ", threshold=" << std::setprecision(3) << r.sor_threshold << " m)\n";
  if (p.use_ror) out << "ROR removed         : " << r.ror_removed << '\n';
  out << "ground points       : " << r.ground.size() << '\n';
  out << "non-ground points   : " << r.non_ground.size() << '\n';
  out << "ground plane        : " << r.ground_plane.normal.x << "x + "
      << r.ground_plane.normal.y << "y + " << r.ground_plane.normal.z
      << "z + " << r.ground_plane.d << " = 0\n";
  if (r.ground_precision >= 0.0)
    out << "ground precision    : " << std::setprecision(4)
        << r.ground_precision << "\n"
        << "ground recall       : " << r.ground_recall << '\n'
        << std::setprecision(3);
  out << "clusters found      : " << r.clusters.size() << "  ("
      << r.clustered_points << " of " << r.non_ground.size()
      << " non-ground points clustered)\n";
  for (std::size_t i = 0; i < r.clusters.size(); ++i) {
    const Cluster& c = r.clusters[i];
    out << "  cluster " << i << ": " << c.indices.size() << " pts, centroid ("
        << c.centroid.x << ", " << c.centroid.y << ", " << c.centroid.z
        << "), size " << (c.bounds.max.x - c.bounds.min.x) << " x "
        << (c.bounds.max.y - c.bounds.min.y) << " x "
        << (c.bounds.max.z - c.bounds.min.z) << " m\n";
  }
  out << "pipeline time       : " << std::setprecision(1) << r.elapsed_ms
      << " ms\n";
  return out.str();
}

}  // namespace lpf
