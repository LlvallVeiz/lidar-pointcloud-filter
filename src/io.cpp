#include "io.hpp"

#include <cctype>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace lpf {
namespace {

bool looks_numeric(const std::string& s) {
  for (char c : s) {
    if (std::isdigit(static_cast<unsigned char>(c)) || c == '-' || c == '+' ||
        c == '.')
      return true;
    if (!std::isspace(static_cast<unsigned char>(c))) return false;
  }
  return false;
}

}  // namespace

Cloud load_cloud(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open input file: " + path);
  Cloud cloud;
  std::string line;
  std::size_t lineno = 0;
  while (std::getline(in, line)) {
    ++lineno;
    if (line.empty() || line[0] == '#') continue;
    if (!looks_numeric(line)) continue;  // header such as "x,y,z,class"
    for (char& c : line)
      if (c == ',' || c == ';' || c == '\t') c = ' ';
    std::istringstream ss(line);
    double x, y, z;
    if (!(ss >> x >> y >> z))
      throw std::runtime_error("malformed point at " + path + ":" +
                               std::to_string(lineno));
    cloud.emplace_back(x, y, z);
  }
  return cloud;
}

void save_xyz(const std::string& path, const Cloud& cloud) {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot open output file: " + path);
  out << std::fixed << std::setprecision(4);
  for (const Point& p : cloud) out << p.x << ' ' << p.y << ' ' << p.z << '\n';
}

void save_classified_csv(const std::string& path, const Cloud& cloud,
                         const std::vector<std::string>& classes) {
  if (cloud.size() != classes.size())
    throw std::runtime_error("classified CSV: cloud/classes size mismatch");
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot open output file: " + path);
  out << "x,y,z,class\n" << std::fixed << std::setprecision(4);
  for (std::size_t i = 0; i < cloud.size(); ++i)
    out << cloud[i].x << ',' << cloud[i].y << ',' << cloud[i].z << ','
        << classes[i] << '\n';
}

}  // namespace lpf
