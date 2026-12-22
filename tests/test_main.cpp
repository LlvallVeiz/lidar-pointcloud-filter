// Unit tests with hand-computed expectations where possible.
#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>

#include "clustering.hpp"
#include "filters.hpp"
#include "harness.hpp"
#include "io.hpp"
#include "pipeline.hpp"
#include "ransac.hpp"
#include "scene.hpp"

using namespace lpf;

namespace {

void test_voxel_hand_computed() {
  // Three points in one 0.3 m voxel: centroid x = (0 + 0.1 + 0.2)/3 = 0.1.
  Cloud cloud = {{0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {0.2, 0.0, 0.0}};
  Cloud out = voxel_downsample(cloud, 0.3);
  CHECK(out.size() == 1);
  CHECK_NEAR(out[0].x, 0.1, 1e-12);
  CHECK_NEAR(out[0].y, 0.0, 1e-12);

  // Negative coordinates floor into a different voxel than positive ones:
  // floor(-0.1/0.3) = -1, floor(0.1/0.3) = 0  =>  two voxels.
  Cloud neg = {{-0.1, 0.0, 0.0}, {0.1, 0.0, 0.0}};
  CHECK(voxel_downsample(neg, 0.3).size() == 2);

  // Majority label wins inside a voxel.
  Cloud labelled = {{0.0, 0.0, 0.0, kGround},
                    {0.05, 0.0, 0.0, kGround},
                    {0.1, 0.0, 0.0, kNoise}};
  Cloud merged = voxel_downsample(labelled, 0.3);
  CHECK(merged.size() == 1);
  CHECK(merged[0].label == kGround);

  CHECK(voxel_downsample(Cloud{}, 0.2).empty());
}

void test_sor_crafted() {
  // Dense 5x5 grid (0.1 m spacing) plus one far outlier. With k=4 the
  // outlier's mean neighbour distance (~14 m) must exceed
  // global mean + 1.0 * stddev, while every grid point survives.
  Cloud cloud;
  for (int i = 0; i < 5; ++i)
    for (int j = 0; j < 5; ++j) cloud.emplace_back(i * 0.1, j * 0.1, 0.0);
  cloud.emplace_back(10.0, 10.0, 10.0);
  SorResult r = statistical_outlier_removal(cloud, 4, 1.0);
  CHECK(r.removed.size() == 1);
  CHECK(r.kept.size() == 25);
  CHECK_NEAR(r.removed[0].x, 10.0, 1e-12);
  CHECK(r.threshold > 0.1 && r.threshold < 14.0);

  // A uniform grid loses nothing at a generous std_mul (at 1.0 the corner
  // points, whose neighbours are all on one side, legitimately exceed the
  // threshold -- that is the filter working as defined).
  Cloud grid;
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j < 6; ++j) grid.emplace_back(i * 0.2, j * 0.2, 0.0);
  CHECK(statistical_outlier_removal(grid, 4, 3.0).removed.empty());
}

void test_ror_crafted() {
  Cloud cloud;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) cloud.emplace_back(i * 0.1, j * 0.1, 0.0);
  cloud.emplace_back(5.0, 5.0, 5.0);  // isolated
  RorResult r = radius_outlier_removal(cloud, 0.25, 3);
  CHECK(r.removed.size() == 1);
  CHECK(r.kept.size() == 16);
}

void test_plane_fit_exact() {
  // Points exactly on z = 0.1x + 0.05y + 1.
  Cloud cloud;
  for (double x = -2; x <= 2; x += 1)
    for (double y = -2; y <= 2; y += 1)
      cloud.emplace_back(x, y, 0.1 * x + 0.05 * y + 1.0);
  Plane plane;
  CHECK(fit_plane_least_squares(cloud, plane));
  // Normal proportional to (-0.1, -0.05, 1), normalised, pointing up.
  const double len = std::sqrt(0.01 + 0.0025 + 1.0);
  CHECK_NEAR(plane.normal.x, -0.1 / len, 1e-9);
  CHECK_NEAR(plane.normal.y, -0.05 / len, 1e-9);
  CHECK_NEAR(plane.normal.z, 1.0 / len, 1e-9);
  CHECK_NEAR(plane.d, -1.0 / len, 1e-9);
  CHECK_NEAR(plane.distance(Point{0, 0, 1.0}), 0.0, 1e-9);

  // Collinear triple has no plane.
  Plane dummy;
  CHECK(!plane_from_3_points({0, 0, 0}, {1, 0, 0}, {2, 0, 0}, dummy));
}

void test_ransac_recovers_plane() {
  // 200 points on z = 0.1x + 0.05y + 1 (tiny noise) + 30 points floating
  // 1-2 m above it. RANSAC must recover the plane and ~all inliers.
  std::mt19937 rng(123);
  std::uniform_real_distribution<double> ux(-5, 5), uy(-5, 5), uh(1.0, 2.0);
  std::normal_distribution<double> noise(0.0, 0.005);
  Cloud cloud;
  for (int i = 0; i < 200; ++i) {
    const double x = ux(rng), y = uy(rng);
    cloud.emplace_back(x, y, 0.1 * x + 0.05 * y + 1.0 + noise(rng));
  }
  for (int i = 0; i < 30; ++i) {
    const double x = ux(rng), y = uy(rng);
    cloud.emplace_back(x, y, 0.1 * x + 0.05 * y + 1.0 + uh(rng));
  }
  RansacParams params;
  params.iterations = 300;
  params.distance_threshold = 0.05;
  params.seed = 7;
  RansacResult r = ransac_plane(cloud, params);
  const double len = std::sqrt(0.01 + 0.0025 + 1.0);
  CHECK(r.inlier_indices.size() >= 195);
  CHECK(r.outlier_indices.size() <= 35);
  CHECK_NEAR(r.plane.normal.x, -0.1 / len, 0.01);
  CHECK_NEAR(r.plane.normal.y, -0.05 / len, 0.01);
  CHECK_NEAR(r.plane.normal.z, 1.0 / len, 0.01);
  CHECK_NEAR(r.plane.d, -1.0 / len, 0.02);

  // Deterministic: same seed, same result.
  RansacResult again = ransac_plane(cloud, params);
  CHECK(again.inlier_indices.size() == r.inlier_indices.size());
  CHECK_NEAR(again.plane.d, r.plane.d, 1e-12);
}

void test_clustering_counts() {
  // Two tight blobs 10 m apart + 2 stray points.
  Cloud cloud;
  std::mt19937 rng(9);
  std::normal_distribution<double> blob(0.0, 0.05);
  for (int i = 0; i < 40; ++i)
    cloud.emplace_back(blob(rng), blob(rng), blob(rng));
  for (int i = 0; i < 25; ++i)
    cloud.emplace_back(10 + blob(rng), blob(rng), blob(rng));
  cloud.emplace_back(5.0, 5.0, 5.0);
  cloud.emplace_back(-5.0, -5.0, 3.0);

  auto clusters = euclidean_clustering(cloud, 0.3, 10);
  CHECK(clusters.size() == 2);
  CHECK(clusters[0].indices.size() == 40);  // largest first
  CHECK(clusters[1].indices.size() == 25);
  CHECK_NEAR(clusters[0].centroid.x, 0.0, 0.1);
  CHECK_NEAR(clusters[1].centroid.x, 10.0, 0.1);

  // min_size above both blobs => nothing survives.
  CHECK(euclidean_clustering(cloud, 0.3, 100).empty());
}

void test_io_roundtrip() {
  const std::string path = "tests/tmp_roundtrip.xyz";
  Cloud cloud = {{1.0, 2.0, 3.0}, {-4.5, 0.25, 0.125}, {0.0, 0.0, 0.0}};
  save_xyz(path, cloud);
  Cloud back = load_cloud(path);
  CHECK(back.size() == 3);
  CHECK_NEAR(back[1].x, -4.5, 1e-4);
  CHECK_NEAR(back[1].z, 0.125, 1e-4);
  std::remove(path.c_str());

  // CSV with header + extra column reads back as plain points.
  const std::string csv = "tests/tmp_classified.csv";
  {
    std::ofstream out(csv);
    out << "x,y,z,class\n1.0,2.0,3.0,ground\n4.0,5.0,6.0,object\n";
  }
  Cloud from_csv = load_cloud(csv);
  CHECK(from_csv.size() == 2);
  CHECK_NEAR(from_csv[1].z, 6.0, 1e-9);
  std::remove(csv.c_str());
}

void test_scene_determinism_and_labels() {
  Scene a = generate_scene(SceneParams{});
  Scene b = generate_scene(SceneParams{});
  CHECK(a.cloud.size() == b.cloud.size());
  CHECK_NEAR(a.cloud[0].x, b.cloud[0].x, 0.0);
  CHECK_NEAR(a.cloud[100].z, b.cloud[100].z, 0.0);
  // 6000 ground + 3*900 box + 4*350 vegetation + 300 noise = 10400.
  CHECK(a.cloud.size() == 10400);
  int ground = 0, object = 0, noise = 0;
  for (const Point& p : a.cloud) {
    if (p.label == kGround) ++ground;
    else if (p.label == kObject) ++object;
    else if (p.label == kNoise) ++noise;
  }
  CHECK(ground == 6000);
  CHECK(object == 4100);
  CHECK(noise == 300);
  // True normal for z = 0.02x - 0.01y: proportional to (-0.02, 0.01, 1).
  CHECK(a.true_normal.z > 0.999);
  CHECK_NEAR(a.true_d, 0.0, 1e-12);
}

void test_pipeline_on_scene() {
  Scene scene = generate_scene(SceneParams{});
  PipelineResult r = run_pipeline(scene.cloud, PipelineParams{});
  CHECK(r.input_points == 10400);
  CHECK(r.after_voxel < r.input_points);
  CHECK(r.sor_removed > 0);              // noise points get removed
  CHECK(r.ground.size() > r.non_ground.size());
  CHECK(r.ground_precision > 0.9);
  CHECK(r.ground_recall > 0.9);
  // 3 boxes + 4 vegetation clusters = 7 objects; allow merging/splitting
  // slack but the count must be in a sane band.
  CHECK(r.clusters.size() >= 5 && r.clusters.size() <= 10);
  // Recovered plane close to the true tilted ground.
  CHECK_NEAR(r.ground_plane.normal.x, scene.true_normal.x, 0.01);
  CHECK_NEAR(r.ground_plane.normal.y, scene.true_normal.y, 0.01);
  CHECK_NEAR(r.ground_plane.d, scene.true_d, 0.05);
}

}  // namespace

int main() {
  test_voxel_hand_computed();
  test_sor_crafted();
  test_ror_crafted();
  test_plane_fit_exact();
  test_ransac_recovers_plane();
  test_clustering_counts();
  test_io_roundtrip();
  test_scene_determinism_and_labels();
  test_pipeline_on_scene();
  std::printf("%d checks, %d failures\n", test::checks(), test::failures());
  return test::failures() == 0 ? 0 : 1;
}
