#pragma once

#include <cmath>
#include <istream>
#include <stdexcept>

namespace fr3 {
// Signed axis numbers are 1=X, 2=Y, 3=Z. The tool frame is frozen at start.
struct ForceParameters {
  enum Mode { Give, Receive };
  int mode{}, tool{}, axis{};
  double timeout{};

  void parse(std::istream& in) {
    if (!(in >> mode >> tool >> axis >> timeout))
      throw std::invalid_argument("Incomplete FORCE command");
    auto valid_axis = [](int a) { return a >= -3 && a <= 3 && a != 0; };
    auto range = [](double x, double low, double high) {
      return std::isfinite(x) && x >= low && x <= high;
    };
    if (mode < Give || mode > Receive || (tool != 0 && tool != 1) ||
        !valid_axis(axis) || !range(timeout, 1, 60))
      throw std::invalid_argument("Invalid FORCE mode, frame, axis or timeout");
  }
};
}  // namespace fr3
