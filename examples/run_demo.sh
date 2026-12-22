#!/usr/bin/env bash
# Build, run the unit tests, run the seeded demo, and regenerate the
# preview plot from the classified points the demo exports.
set -euo pipefail
cd "$(dirname "$0")/.."

make lidar_filter
make test
./lidar_filter demo --export-classified assets/classified.csv
python3 tools/make_preview.py assets/classified.csv assets/preview.png

echo
echo "Try it on the bundled sample excerpt:"
./lidar_filter stats examples/sample.xyz
