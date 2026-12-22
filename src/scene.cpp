#include "scene.hpp"

#include <algorithm>
#include <array>
#include <random>

namespace lpf {
namespace {

struct Box { double cx, cy, sx, sy, height; };

// Sample a point on the visible surface of an axis-aligned box sitting on
// the ground plane (top face weighted heaviest, like a LiDAR sees it).
Point sample_box(const Box& b, const SceneParams& sp, std::mt19937& rng) {
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  const double ground_z = sp.plane_a * b.cx + sp.plane_b * b.cy + sp.plane_c;
  const double r = u01(rng);
  double x, y, z;
  if (r < 0.55) {  // top
    x = b.cx + (u01(rng) - 0.5) * b.sx;
    y = b.cy + (u01(rng) - 0.5) * b.sy;
    z = ground_z + b.height;
  } else if (r < 0.80) {  // long sides
    x = b.cx + (u01(rng) - 0.5) * b.sx;
    y = b.cy + (u01(rng) < 0.5 ? -0.5 : 0.5) * b.sy;
    z = ground_z + u01(rng) * b.height;
  } else {  // short sides
    x = b.cx + (u01(rng) < 0.5 ? -0.5 : 0.5) * b.sx;
    y = b.cy + (u01(rng) - 0.5) * b.sy;
    z = ground_z + u01(rng) * b.height;
  }
  std::normal_distribution<double> jitter(0.0, 0.015);
  return {x + jitter(rng), y + jitter(rng), z + jitter(rng), kObject};
}

}  // namespace

Scene generate_scene(const SceneParams& sp) {
  Scene scene;
  scene.params = sp;
  std::mt19937 rng(sp.seed);
  std::uniform_real_distribution<double> ux(-sp.extent_x, sp.extent_x);
  std::uniform_real_distribution<double> uy(-sp.extent_y, sp.extent_y);
  std::normal_distribution<double> ground_noise(0.0, sp.ground_noise_sigma);

  Cloud& cloud = scene.cloud;
  cloud.reserve(static_cast<std::size_t>(sp.ground_points +
                                         3 * sp.box_points_each +
                                         4 * sp.veg_points_each +
                                         sp.noise_points));

  for (int i = 0; i < sp.ground_points; ++i) {
    const double x = ux(rng), y = uy(rng);
    const double z = sp.plane_a * x + sp.plane_b * y + sp.plane_c +
                     ground_noise(rng);
    cloud.emplace_back(x, y, z, kGround);
  }

  // Vehicle-like box, crate, low wall.
  const std::array<Box, 3> boxes = {Box{-6.0, 3.0, 4.2, 1.8, 1.5},
                                    Box{4.0, -4.0, 1.5, 1.5, 1.5},
                                    Box{8.0, 4.5, 3.0, 0.8, 2.0}};
  for (const Box& b : boxes)
    for (int i = 0; i < sp.box_points_each; ++i)
      cloud.push_back(sample_box(b, sp, rng));

  // Vegetation-like clusters: anisotropic Gaussian blobs above ground.
  const std::array<Point, 4> veg_centres = {Point{-10.0, -5.0, 1.1},
                                            Point{-2.0, 6.5, 1.3},
                                            Point{6.0, 0.5, 1.0},
                                            Point{11.0, -6.0, 1.4}};
  std::normal_distribution<double> veg_xy(0.0, 0.55), veg_z(0.0, 0.45);
  for (const Point& c : veg_centres) {
    const double gz = sp.plane_a * c.x + sp.plane_b * c.y + sp.plane_c;
    for (int i = 0; i < sp.veg_points_each; ++i) {
      double z = gz + c.z + veg_z(rng);
      z = std::max(z, gz + 0.15);  // foliage does not go under the road
      cloud.emplace_back(c.x + veg_xy(rng), c.y + veg_xy(rng), z, kObject);
    }
  }

  // Uniform noise / outliers floating in the scene volume.
  std::uniform_real_distribution<double> uz(-0.5, 4.0);
  for (int i = 0; i < sp.noise_points; ++i)
    cloud.emplace_back(ux(rng), uy(rng), uz(rng), kNoise);

  // Shuffle so input order carries no label information (like a real scan).
  std::shuffle(cloud.begin(), cloud.end(), rng);

  Point n{-sp.plane_a, -sp.plane_b, 1.0};
  const double len = norm(n);
  scene.true_normal = n * (1.0 / len);
  scene.true_d = -sp.plane_c / len;
  return scene;
}

}  // namespace lpf
