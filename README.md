# lidar-pointcloud-filter

A dependency-free C++17 implementation of the classic LiDAR point cloud
preprocessing pipeline — voxel-grid downsampling, statistical and radius
outlier removal, RANSAC ground-plane segmentation, and Euclidean
clustering — built from scratch to understand how the algorithms inside
libraries like PCL and Open3D actually work. It ships with a seeded
synthetic scene generator (tilted ground, box objects, vegetation-like
clusters, noise) whose per-point ground-truth labels let the pipeline
report real precision/recall numbers instead of eyeballed results.

![preview](assets/preview.png)

*Preview rendered from the demo's actual classified output
(`tools/make_preview.py`): 8,542 points after voxel downsampling,
5,499 ground / 2,778 object / 265 removed outliers.*

## The problem

Raw LiDAR scans are dense, noisy, and mostly ground. Before perception
code can reason about objects, a scan has to be thinned to a predictable
density, stripped of stray noise returns, separated into ground vs.
non-ground, and grouped into individual objects. This project implements
that whole chain with no external dependencies — every algorithm,
including the eigensolver used for plane refitting, is written from first
principles and covered by tests with hand-computed expectations.

## Features

- **Voxel-grid downsampling** — one centroid per occupied voxel
  (majority-label aware, deterministic output order)
- **Statistical outlier removal (SOR)** — mean kNN distance vs.
  global mean + `std_mul` × stddev, exact brute-force neighbours
- **Radius outlier removal (ROR)** — minimum neighbours within a radius
- **RANSAC ground segmentation** — seeded sampling, near-horizontal plane
  prior, total-least-squares refit via a Jacobi eigensolver
- **Euclidean clustering** — grid-hash accelerated connected components
  with per-cluster centroid and bounding-box size
- **Synthetic scene generator** — deterministic (`std::mt19937` seed),
  labelled ground/object/noise points for precision/recall scoring
- **CLI** with `demo`, `filter`, `generate`, and `stats` subcommands;
  XYZ/CSV input and output, classified-CSV export for plotting
- **59 unit checks**, Makefile and CMake builds, `-Wall -Wextra` clean

## Build and run

```bash
make            # builds ./lidar_filter (g++ -std=c++17)
make test       # builds and runs the unit tests
make demo       # seeded synthetic-scene demo
make preview    # demo + regenerate assets/preview.png (needs matplotlib)
```

Or with CMake: `cmake -B build && cmake --build build && ctest --test-dir build`.

```bash
./lidar_filter demo --seed 42
./lidar_filter generate scene.xyz --seed 42
./lidar_filter filter scene.xyz cleaned.xyz --ground-out ground.xyz --objects-out objects.xyz
./lidar_filter stats examples/sample.xyz
./lidar_filter demo --voxel 0.2 --sor-k 16 --sor-std 1.5 --ransac-thresh 0.1 --cluster-tol 0.5
```

## Example output (real run, seed 42)

```
$ ./lidar_filter demo
synthetic scene (seed 42): 10400 points
input points        : 10400
after voxel (0.150 m) : 8542
SOR removed         : 265  (k=12, std_mul=1.00, threshold=0.701 m)
ground points       : 5499
non-ground points   : 2778
ground plane        : -0.020x + 0.010y + 1.000z + -0.000 = 0
ground precision    : 0.9905
ground recall       : 1.0000
clusters found      : 7  (2701 of 2778 non-ground points clustered)
  cluster 0: 676 pts, centroid (-5.971, 2.983, 1.030), size 4.571 x 1.883 x 1.480 m
  cluster 1: 427 pts, centroid (8.034, 4.478, 1.530), size 3.060 x 0.893 x 2.212 m
  cluster 2: 349 pts, centroid (3.982, -3.967, 1.121), size 1.553 x 1.567 x 1.702 m
  cluster 3: 322 pts, centroid (11.028, -5.979, 1.714), size 2.902 x 3.076 x 2.470 m
  cluster 4: 313 pts, centroid (-10.005, -4.972, 0.942), size 3.083 x 3.064 x 2.212 m
  cluster 5: 310 pts, centroid (6.007, 0.493, 1.120), size 2.618 x 2.629 x 1.976 m
  cluster 6: 304 pts, centroid (-1.988, 6.510, 1.216), size 2.511 x 2.837 x 2.231 m
```

The scene contains exactly 7 objects (3 boxes + 4 vegetation clusters)
and the pipeline finds all 7, recovers the true tilted ground plane
(`z = 0.02x − 0.01y`), and scores 0.9905 ground precision / 1.0000 recall
against the generator's labels. Full captured output, including timing,
is in `examples/demo_output.txt`; `examples/run_demo.sh` reproduces
everything end to end.

## Design decisions

- **Exact kNN over kd-tree approximation** — SOR is brute-force O(n²)
  (squared distances, sqrt only for the k winners). At ~8.5k
  post-voxel points the full pipeline runs in a few seconds, and exact
  neighbours keep test expectations hand-computable.
- **Grid hash for clustering** — cell size equals the tolerance, so only
  the 27 adjacent cells are checked; near-linear in practice.
- **Jacobi eigensolver instead of Eigen** — the plane refit needs the
  smallest eigenvector of a symmetric 3×3 covariance matrix; cyclic
  Jacobi rotations solve it deterministically in ~40 lines.
- **Near-horizontal RANSAC prior** — candidate planes with |n.z| < 0.7
  are rejected before scoring, so a wall cannot win the ground vote.
  This is an explicit, documented assumption.
- **Seeded everything** — scene and RANSAC seeds make the demo, tests,
  and preview image bit-for-bit reproducible.

See `docs/DESIGN.md` for the module map and `docs/RESEARCH.md` for the
algorithm background and references (PCL, RANSAC, Open3D).

## Limitations

- Single global ground plane: ramps, curbs, and multi-level ground need
  patch-wise or cloth-simulation filters.
- SOR's global threshold assumes roughly uniform density; real LiDAR
  density falls off with range, so distant legitimate points can be
  trimmed (visible mildly in the demo's sparse vegetation).
- Euclidean clustering merges touching objects and splits sparse ones;
  the tolerance is a trade-off.
- Brute-force neighbour search does not scale to raw million-point
  scans; a kd-tree/octree is the obvious next step.
- Input format is plain XYZ/CSV only (no PCD/LAS/PLY).

## Skills

C++17, point cloud processing, LiDAR perception preprocessing, voxel grid
downsampling, statistical outlier removal, RANSAC plane segmentation,
Euclidean clustering, computational geometry, Jacobi eigenvalue algorithm,
synthetic data generation, unit testing, CMake, Makefile, Python,
matplotlib data visualisation

## License

MIT — see [LICENSE](LICENSE).

Built by [Muhammad Rivaldy Pratama](https://github.com/LlvallVeiz) (LlvallVeiz).
