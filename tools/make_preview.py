#!/usr/bin/env python3
"""Render assets/preview.png from a classified CSV exported by the C++ CLI.

Usage:
    ./lidar_filter demo --export-classified assets/classified.csv
    python3 tools/make_preview.py assets/classified.csv assets/preview.png

The plot shows the exact points the pipeline classified (top-down and side
views), coloured ground / object / removed-noise, with counts in the title
taken from the CSV itself -- nothing is hard-coded.
"""
import csv
import sys
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLOURS = {"ground": "#8a94a6", "object": "#20a145", "removed": "#d64541"}
LABELS = {"ground": "ground (RANSAC plane)",
          "object": "non-ground objects",
          "removed": "removed outliers (SOR)"}


def load(path):
    points = defaultdict(list)
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            points[row["class"]].append(
                (float(row["x"]), float(row["y"]), float(row["z"])))
    return points


def scatter(ax, points, xi, yi, size):
    for cls in ("ground", "object", "removed"):
        pts = points.get(cls, [])
        if not pts:
            continue
        ax.scatter([p[xi] for p in pts], [p[yi] for p in pts],
                   s=size, c=COLOURS[cls], label=f"{LABELS[cls]}: {len(pts)}",
                   linewidths=0, alpha=0.75)


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else "assets/classified.csv"
    dst = sys.argv[2] if len(sys.argv) > 2 else "assets/preview.png"
    points = load(src)
    total = sum(len(v) for v in points.values())

    fig, (top, side) = plt.subplots(1, 2, figsize=(13, 5.2),
                                    gridspec_kw={"width_ratios": [1.55, 1]})
    scatter(top, points, 0, 1, 2.5)
    top.set_xlabel("x (m)")
    top.set_ylabel("y (m)")
    top.set_title("Top-down view")
    top.set_aspect("equal")
    top.grid(alpha=0.25)
    top.legend(loc="upper right", fontsize=8, framealpha=0.9)

    scatter(side, points, 0, 2, 2.5)
    side.set_xlabel("x (m)")
    side.set_ylabel("z (m)")
    side.set_title("Side view")
    side.grid(alpha=0.25)

    fig.suptitle(
        "lidar-pointcloud-filter demo (seed 42): "
        f"{total} points after voxel downsampling, "
        f"{len(points.get('ground', []))} ground / "
        f"{len(points.get('object', []))} object / "
        f"{len(points.get('removed', []))} removed",
        fontsize=11)
    fig.tight_layout()
    fig.savefig(dst, dpi=140)
    print(f"wrote {dst} from {src}: {total} points "
          f"({ {k: len(v) for k, v in sorted(points.items())} })")


if __name__ == "__main__":
    main()
