#pragma once
// XYZ / CSV point cloud IO.
// Accepted input: one point per line, "x y z" or "x,y,z" (extra columns are
// ignored, so classified CSV exported by this tool can be read back).
// Lines starting with '#' and a non-numeric header line are skipped.
#include <string>
#include <vector>
#include "point.hpp"

namespace lpf {

// Throws std::runtime_error on missing file or a malformed numeric line.
Cloud load_cloud(const std::string& path);

// Writes "x y z" lines with fixed precision.
void save_xyz(const std::string& path, const Cloud& cloud);

// Writes "x,y,z,class" CSV; classes[i] is a short tag such as
// "ground", "object" or "removed". Used for the preview plot.
void save_classified_csv(const std::string& path, const Cloud& cloud,
                         const std::vector<std::string>& classes);

}  // namespace lpf
