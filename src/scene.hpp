#pragma once
// Deterministic synthetic LiDAR-like scene generator.
//
// The scene is deliberately simple but structurally realistic: a slightly
// tilted ground plane, three box-shaped objects (vehicle / crate / wall),
// four vegetation-like Gaussian clusters, and uniformly scattered noise /
// outlier points. Every point carries a ground-truth label so the pipeline
// can report precision/recall against known truth instead of eyeballing.
#include <cstdint>
#include "point.hpp"

namespace lpf {

struct SceneParams {
  std::uint32_t seed = 42;
  int ground_points = 6000;
  int box_points_each = 900;    // 3 boxes
  int veg_points_each = 350;    // 4 clusters
  int noise_points = 300;
  double extent_x = 15.0;       // ground spans [-extent_x, extent_x]
  double extent_y = 10.0;       // ground spans [-extent_y, extent_y]
  // Ground plane: z = a*x + b*y + c  (gentle tilt, like a real road crown).
  double plane_a = 0.02;
  double plane_b = -0.01;
  double plane_c = 0.0;
  double ground_noise_sigma = 0.02;  // range noise on ground returns (m)
};

struct Scene {
  Cloud cloud;
  SceneParams params;
  // True plane in normalised form n . p + d = 0, n pointing up.
  Point true_normal;
  double true_d = 0.0;
};

Scene generate_scene(const SceneParams& params = SceneParams{});

}  // namespace lpf
