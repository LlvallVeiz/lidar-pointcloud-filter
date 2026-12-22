// lidar-pointcloud-filter CLI.
//
//   lidar_filter demo     [--seed N] [pipeline options]
//                         [--export-classified out.csv] [--export-scene out.xyz]
//   lidar_filter filter   <input.xyz> <output.xyz> [pipeline options]
//                         [--ground-out g.xyz] [--objects-out o.xyz]
//   lidar_filter generate <output.xyz> [--seed N]
//   lidar_filter stats    <input.xyz>
//
// Pipeline options:
//   --voxel M --sor-k N --sor-std F --ror --ror-radius M --ror-min N
//   --ransac-iter N --ransac-thresh M --cluster-tol M --min-cluster N
#include <cstring>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "io.hpp"
#include "pipeline.hpp"
#include "scene.hpp"

namespace {

using Args = std::map<std::string, std::string>;

Args parse_options(int argc, char** argv, int start,
                   std::vector<std::string>& positional) {
  Args opts;
  for (int i = start; i < argc; ++i) {
    std::string a = argv[i];
    if (a.rfind("--", 0) == 0) {
      if (i + 1 < argc && std::strncmp(argv[i + 1], "--", 2) != 0)
        opts[a] = argv[++i];
      else
        opts[a] = "true";
    } else {
      positional.push_back(a);
    }
  }
  return opts;
}

double opt_double(const Args& o, const char* key, double fallback) {
  auto it = o.find(key);
  return it == o.end() ? fallback : std::stod(it->second);
}
long opt_long(const Args& o, const char* key, long fallback) {
  auto it = o.find(key);
  return it == o.end() ? fallback : std::stol(it->second);
}

lpf::PipelineParams pipeline_params(const Args& o) {
  lpf::PipelineParams p;
  p.voxel_leaf = opt_double(o, "--voxel", p.voxel_leaf);
  p.sor_k = static_cast<int>(opt_long(o, "--sor-k", p.sor_k));
  p.sor_std_mul = opt_double(o, "--sor-std", p.sor_std_mul);
  p.use_ror = o.count("--ror") > 0;
  p.ror_radius = opt_double(o, "--ror-radius", p.ror_radius);
  p.ror_min_neighbors =
      static_cast<int>(opt_long(o, "--ror-min", p.ror_min_neighbors));
  p.ransac.iterations =
      static_cast<int>(opt_long(o, "--ransac-iter", p.ransac.iterations));
  p.ransac.distance_threshold =
      opt_double(o, "--ransac-thresh", p.ransac.distance_threshold);
  p.cluster_tolerance = opt_double(o, "--cluster-tol", p.cluster_tolerance);
  p.min_cluster_size = static_cast<std::size_t>(
      opt_long(o, "--min-cluster", static_cast<long>(p.min_cluster_size)));
  return p;
}

void export_classified(const std::string& path, const lpf::PipelineResult& r) {
  lpf::Cloud all;
  std::vector<std::string> classes;
  auto add = [&](const lpf::Cloud& cloud, const char* tag) {
    for (const lpf::Point& p : cloud) {
      all.push_back(p);
      classes.emplace_back(tag);
    }
  };
  add(r.ground, "ground");
  add(r.non_ground, "object");
  add(r.removed, "removed");
  lpf::save_classified_csv(path, all, classes);
  std::cout << "classified CSV      : " << path << " (" << all.size()
            << " rows)\n";
}

int cmd_demo(const Args& opts) {
  lpf::SceneParams sp;
  sp.seed = static_cast<std::uint32_t>(opt_long(opts, "--seed", sp.seed));
  const lpf::Scene scene = lpf::generate_scene(sp);
  std::cout << "synthetic scene (seed " << sp.seed << "): "
            << scene.cloud.size() << " points\n";
  const lpf::PipelineParams params = pipeline_params(opts);
  const lpf::PipelineResult r = lpf::run_pipeline(scene.cloud, params);
  std::cout << lpf::format_report(r, params);
  auto it = opts.find("--export-classified");
  if (it != opts.end()) export_classified(it->second, r);
  it = opts.find("--export-scene");
  if (it != opts.end()) {
    lpf::save_xyz(it->second, scene.cloud);
    std::cout << "scene XYZ           : " << it->second << '\n';
  }
  return 0;
}

int cmd_filter(const std::vector<std::string>& pos, const Args& opts) {
  if (pos.size() < 2)
    throw std::runtime_error("usage: filter <input.xyz> <output.xyz>");
  const lpf::Cloud input = lpf::load_cloud(pos[0]);
  const lpf::PipelineParams params = pipeline_params(opts);
  const lpf::PipelineResult r = lpf::run_pipeline(input, params);
  std::cout << lpf::format_report(r, params);
  // Output = cleaned cloud (ground + non-ground, outliers removed).
  lpf::Cloud cleaned = r.ground;
  cleaned.insert(cleaned.end(), r.non_ground.begin(), r.non_ground.end());
  lpf::save_xyz(pos[1], cleaned);
  std::cout << "cleaned XYZ         : " << pos[1] << " (" << cleaned.size()
            << " points)\n";
  auto it = opts.find("--ground-out");
  if (it != opts.end()) lpf::save_xyz(it->second, r.ground);
  it = opts.find("--objects-out");
  if (it != opts.end()) lpf::save_xyz(it->second, r.non_ground);
  it = opts.find("--export-classified");
  if (it != opts.end()) export_classified(it->second, r);
  return 0;
}

int cmd_generate(const std::vector<std::string>& pos, const Args& opts) {
  if (pos.empty()) throw std::runtime_error("usage: generate <output.xyz>");
  lpf::SceneParams sp;
  sp.seed = static_cast<std::uint32_t>(opt_long(opts, "--seed", sp.seed));
  const lpf::Scene scene = lpf::generate_scene(sp);
  lpf::save_xyz(pos[0], scene.cloud);
  std::cout << "wrote " << scene.cloud.size() << " points to " << pos[0]
            << " (seed " << sp.seed << ")\n";
  return 0;
}

int cmd_stats(const std::vector<std::string>& pos) {
  if (pos.empty()) throw std::runtime_error("usage: stats <input.xyz>");
  const lpf::Cloud cloud = lpf::load_cloud(pos[0]);
  const lpf::Bounds b = lpf::compute_bounds(cloud);
  const lpf::Point c = lpf::centroid(cloud);
  std::cout << "points   : " << cloud.size() << '\n'
            << "bounds x : [" << b.min.x << ", " << b.max.x << "]\n"
            << "bounds y : [" << b.min.y << ", " << b.max.y << "]\n"
            << "bounds z : [" << b.min.z << ", " << b.max.z << "]\n"
            << "centroid : (" << c.x << ", " << c.y << ", " << c.z << ")\n";
  return 0;
}

void print_help() {
  std::cout
      << "lidar-pointcloud-filter -- LiDAR point cloud filtering and ground\n"
         "segmentation from scratch (voxel grid, statistical/radius outlier\n"
         "removal, RANSAC plane, Euclidean clustering). C++17, no deps.\n\n"
         "Usage:\n"
         "  lidar_filter demo [--seed N] [options]\n"
         "                    [--export-classified out.csv]\n"
         "                    [--export-scene out.xyz]\n"
         "  lidar_filter filter <in.xyz> <out.xyz> [options]\n"
         "                    [--ground-out g.xyz] [--objects-out o.xyz]\n"
         "  lidar_filter generate <out.xyz> [--seed N]\n"
         "  lidar_filter stats <in.xyz>\n\n"
         "Pipeline options (defaults in brackets):\n"
         "  --voxel M        voxel leaf size        [0.15]\n"
         "  --sor-k N        SOR neighbours         [12]\n"
         "  --sor-std F      SOR stddev multiplier  [1.0]\n"
         "  --ror            also run radius outlier removal\n"
         "  --ror-radius M   ROR radius             [0.4]\n"
         "  --ror-min N      ROR min neighbours     [3]\n"
         "  --ransac-iter N  RANSAC iterations      [300]\n"
         "  --ransac-thresh M  plane inlier band    [0.08]\n"
         "  --cluster-tol M  clustering tolerance   [0.45]\n"
         "  --min-cluster N  min cluster size       [20]\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 2) { print_help(); return 0; }
    const std::string cmd = argv[1];
    std::vector<std::string> positional;
    const Args opts = parse_options(argc, argv, 2, positional);
    if (cmd == "demo") return cmd_demo(opts);
    if (cmd == "filter") return cmd_filter(positional, opts);
    if (cmd == "generate") return cmd_generate(positional, opts);
    if (cmd == "stats") return cmd_stats(positional);
    if (cmd == "help" || cmd == "--help" || cmd == "-h") {
      print_help();
      return 0;
    }
    std::cerr << "unknown subcommand: " << cmd << "\n\n";
    print_help();
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
}
