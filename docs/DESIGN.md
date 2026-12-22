# Design

## Module map

| File | Responsibility |
| --- | --- |
| `src/point.hpp` | `Point` (xyz + ground-truth label), vector helpers, bounds/centroid |
| `src/io.hpp/.cpp` | XYZ/CSV loading (headers and extra columns tolerated), XYZ and classified-CSV writing |
| `src/scene.hpp/.cpp` | Seeded synthetic scene: tilted ground, 3 boxes, 4 vegetation clusters, uniform noise, per-point labels |
| `src/filters.hpp/.cpp` | Voxel-grid downsampling, statistical outlier removal, radius outlier removal |
| `src/ransac.hpp/.cpp` | Plane from 3 points, total-least-squares refit (Jacobi eigensolver), RANSAC segmentation |
| `src/clustering.hpp/.cpp` | Euclidean clustering via uniform-grid hash + BFS connected components |
| `src/pipeline.hpp/.cpp` | Stage orchestration, per-stage statistics, ground precision/recall, report formatting |
| `src/main.cpp` | CLI: `demo`, `filter`, `generate`, `stats` subcommands and option parsing |
| `tests/` | Dependency-free harness; hand-computed expectations per module plus an end-to-end scene test |
| `tools/make_preview.py` | Renders `assets/preview.png` from the classified CSV the CLI exports |

## Data flow

```
input cloud ──► voxel grid ──► SOR ──► (optional ROR) ──► RANSAC plane
                                                              │        │
                                                         ground    non-ground
                                                                       │
                                                              Euclidean clustering
                                                                       │
                                                          clusters + centroids
```

Labels (`kGround` / `kObject` / `kNoise`) flow through the pipeline only
for scoring: voxel centroids take the majority label of their voxel, and
the pipeline compares the RANSAC inlier set against the labels to report
precision/recall. Unlabelled real input simply skips that section.

## Key decisions

- **No external dependencies.** C++17 standard library only; the preview
  plot is the single Python/matplotlib piece and is optional.
- **Determinism.** Scene generation and RANSAC are seeded
  (`std::mt19937`); voxel output order is first-seen order, so repeated
  runs produce identical numbers and images.
- **Exact neighbour search.** SOR/ROR are brute force O(n²) with squared
  distances (sqrt only for the k winners). Clustering uses a grid hash
  because it only needs within-tolerance neighbours.
- **Ground prior in RANSAC.** Candidate planes whose normal is far from
  vertical (|n.z| < 0.7) are rejected before scoring, so a wall cannot win
  the consensus vote. This is a deliberate, documented assumption.
- **Refit once.** After RANSAC, the plane is refit by total least squares
  on the inliers and inliers are re-selected once — cheap and removes
  most sampling noise without an EM loop.

## Complexity

For n input points and m points after voxel downsampling: voxel O(n),
SOR O(m²), ROR O(m²) worst case with early exit, RANSAC
O(iterations × m), clustering near O(m) average via the grid hash.
Memory is O(n) throughout.

## Testing strategy

Each module has crafted inputs with hand-computed expectations (voxel
centroid arithmetic, SOR on a grid plus one far outlier, exact plane
recovery, two-blob clustering counts, IO round-trip), plus determinism
checks and an end-to-end test asserting the pipeline recovers the scene's
7 objects with ground precision/recall above 0.9.
