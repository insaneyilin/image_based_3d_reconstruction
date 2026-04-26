#include "ibmr/io/correspondences.hpp"

#include <cctype>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace ibmr {
namespace io {

namespace {

bool IsCommentOrBlank(const std::string& line) {
  std::size_t i = 0;
  while (i < line.size() && std::isspace(static_cast<unsigned char>(line[i]))) {
    ++i;
  }
  if (i >= line.size()) {
    return true;
  }
  return line[i] == '#';
}

bool ParseFourDoublesLine(const std::string& line, double* x1, double* y1,
                          double* x2, double* y2) {
  std::istringstream iss(line);
  if (!(iss >> *x1 >> *y1 >> *x2 >> *y2)) {
    return false;
  }
  iss >> std::ws;
  return iss.eof();
}

bool ParseSingleIntLine(const std::string& line, int* n) {
  std::istringstream iss(line);
  if (!(iss >> *n)) {
    return false;
  }
  iss >> std::ws;
  return iss.eof();
}

}  // namespace

bool LoadCorrespondences2d2d(const std::string& path, Eigen::MatrixXd* out) {
  if (out == nullptr) {
    return false;
  }
  *out = Eigen::MatrixXd(4, 0);
  std::ifstream in(path);
  if (!in) {
    std::fprintf(stderr,
                 "ibmr::io::LoadCorrespondences2d2d: cannot open '%s'\n",
                 path.c_str());
    return false;
  }
  std::vector<double> buf;
  std::string line;
  bool saw_optional_count = false;
  while (std::getline(in, line)) {
    if (IsCommentOrBlank(line)) {
      continue;
    }
    double x1 = 0.0;
    double y1 = 0.0;
    double x2 = 0.0;
    double y2 = 0.0;
    if (ParseFourDoublesLine(line, &x1, &y1, &x2, &y2)) {
      buf.push_back(x1);
      buf.push_back(y1);
      buf.push_back(x2);
      buf.push_back(y2);
      continue;
    }
    int maybe_count = 0;
    if (!saw_optional_count && ParseSingleIntLine(line, &maybe_count)) {
      saw_optional_count = true;
      continue;
    }
    std::fprintf(stderr,
                 "ibmr::io::LoadCorrespondences2d2d: bad line in '%s': %s\n",
                 path.c_str(), line.c_str());
    return false;
  }
  const int n = static_cast<int>(buf.size() / 4);
  if (n <= 0) {
    std::fprintf(stderr,
                 "ibmr::io::LoadCorrespondences2d2d: no points in '%s'\n",
                 path.c_str());
    return false;
  }
  Eigen::MatrixXd m(4, n);
  for (int i = 0; i < n; ++i) {
    m(0, i) = buf[static_cast<std::size_t>(i) * 4U + 0U];
    m(1, i) = buf[static_cast<std::size_t>(i) * 4U + 1U];
    m(2, i) = buf[static_cast<std::size_t>(i) * 4U + 2U];
    m(3, i) = buf[static_cast<std::size_t>(i) * 4U + 3U];
  }
  *out = m;
  return true;
}

}  // namespace io
}  // namespace ibmr
