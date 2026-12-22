# Research notes

This project re-implements, from scratch and with no external dependencies,
the classic point-cloud preprocessing chain that production libraries such
as PCL and Open3D provide: voxel-grid downsampling, statistical and radius
outlier removal, RANSAC plane segmentation, and Euclidean clustering. The
goal is to understand each algorithm's mechanics and failure modes, not to
compete with those libraries.

## Why this chain, in this order

Raw LiDAR scans are dense, noisy, and dominated by ground returns. The
standard preprocessing order used in robotics perception is:

1. **Downsample first.** A voxel grid bounds the point density uniformly,
   which makes every later stage's cost predictable and its parameters
   (neighbour counts, radii) meaningful across the scan. PCL's
   `VoxelGrid` replaces each occupied voxel with the centroid of its
   points, exactly as implemented here.
2. **Remove outliers before segmentation.** Statistical outlier removal
   (SOR) assumes points on real surfaces have neighbours at a consistent
   distance, while noise returns are isolated: for each point it averages
   the distance to its *k* nearest neighbours and drops points whose mean
   exceeds the global mean plus a multiple of the standard deviation.
   Radius outlier removal is the simpler cousin: too few neighbours inside
   a fixed radius means the point is dropped. Doing this before plane
   fitting stops stray points from polluting the RANSAC inlier set.
3. **Segment the ground with RANSAC.** RANSAC (Fischler & Bolles, 1981)
   repeatedly samples a minimal subset (3 points define a plane), counts
   inliers within a distance band, and keeps the largest consensus set.
   Because the ground is usually the single largest planar surface, the
   winning plane is the ground even when a third of the scan is objects
   and noise. A total-least-squares refit on the inliers (centroid plus
   smallest covariance eigenvector) then removes the sampling jitter.
4. **Cluster what is left.** Euclidean clustering groups non-ground points
   by connectivity under a distance tolerance — the connected-components
   step that turns "not ground" into individual objects (vehicles, crates,
   vegetation) with centroids and bounding boxes for downstream tracking.

## Design choices worth noting

- **Exact kNN, no kd-tree.** SOR here is brute force O(n²). After voxel
  downsampling to ~8.5k points that is ~73M distance evaluations and runs
  in a couple of seconds; a kd-tree (as in PCL/Open3D) would be the first
  optimisation for larger scans. Exactness was preferred over speed so
  test expectations can be hand-computed.
- **Grid hash for clustering.** Connected components only needs neighbours
  within the tolerance, so a uniform grid with cell size = tolerance and
  a 27-cell neighbourhood check gives near-linear behaviour without a
  spatial index library.
- **Jacobi eigensolver instead of Eigen.** The plane refit needs the
  smallest eigenvector of a symmetric 3×3 covariance matrix; cyclic
  Jacobi rotations solve that in ~40 lines, deterministically.
- **Seeded everything.** The scene generator and RANSAC take explicit
  seeds (`std::mt19937`), so the demo, the tests, and the preview image
  are bit-for-bit reproducible.
- **Ground-truth scoring.** The synthetic scene labels every point
  (ground / object / noise) and voxel centroids inherit the majority
  label, so the pipeline reports ground precision/recall against known
  truth rather than relying on visual inspection.

## Known limitations of the classic approach

- A single global plane fails on ramps, curbs, and multi-level ground;
  production systems use patch-wise or cloth-simulation ground filters.
- SOR's global threshold assumes roughly uniform density; real LiDAR
  density falls off with range, so distant legitimate points can be
  trimmed. The demo shows this mildly: a few sparse vegetation points are
  removed along with the noise.
- Euclidean clustering merges objects that touch (or nearly touch) and
  splits sparse objects; the tolerance is a trade-off, not a truth.

## References

1. R. B. Rusu and S. Cousins, "3D is here: Point Cloud Library (PCL),"
   *2011 IEEE International Conference on Robotics and Automation
   (ICRA)*, Shanghai, China, 2011, pp. 1–4.
   doi: [10.1109/ICRA.2011.5980567](https://doi.org/10.1109/ICRA.2011.5980567)
2. R. B. Rusu, Z. C. Marton, N. Blodow, M. Dolha, and M. Beetz,
   "Towards 3D Point Cloud Based Object Maps for Household Environments,"
   *Robotics and Autonomous Systems*, vol. 56, no. 11, pp. 927–941, 2008.
   doi: [10.1016/j.ras.2008.08.005](https://doi.org/10.1016/j.ras.2008.08.005)
   (statistical outlier removal and Euclidean cluster extraction)
3. M. A. Fischler and R. C. Bolles, "Random Sample Consensus: A Paradigm
   for Model Fitting with Applications to Image Analysis and Automated
   Cartography," *Communications of the ACM*, vol. 24, no. 6,
   pp. 381–395, 1981.
   doi: [10.1145/358669.358692](https://doi.org/10.1145/358669.358692)
4. R. Schnabel, R. Wahl, and R. Klein, "Efficient RANSAC for Point-Cloud
   Shape Detection," *Computer Graphics Forum*, vol. 26, no. 2,
   pp. 214–226, 2007.
   doi: [10.1111/j.1467-8659.2007.01016.x](https://doi.org/10.1111/j.1467-8659.2007.01016.x)
5. Q.-Y. Zhou, J. Park, and V. Koltun, "Open3D: A Modern Library for 3D
   Data Processing," *arXiv:1801.09847*, 2018.
   [https://arxiv.org/abs/1801.09847](https://arxiv.org/abs/1801.09847)
