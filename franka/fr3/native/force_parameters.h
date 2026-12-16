#pragma once

#include <array>
#include <cmath>
#include <istream>
#include <stdexcept>

namespace fr3 {
// Signed axis numbers are 1=X, 2=Y, 3=Z. The tool frame is frozen at start.
struct ForceParameters {
  enum Mode { Press, Wipe, Give, Receive };
  int mode{}, tool{}, axis{}, tangent{};
  double target{}, hold{}, travel{}, stroke{}, speed{}, timeout{};

  bool handover() const { return mode == Give || mode == Receive; }

  void parse(std::istream& in) {
    if (!(in >> mode >> tool >> axis >> tangent >> target >> hold >> travel >> stroke >> speed >> timeout))
      throw std::invalid_argument("Incomplete FORCE command");
    auto valid_axis = [](int a) { return a >= -3 && a <= 3 && a != 0; };
    auto range = [](double x, double low, double high) {
      return std::isfinite(x) && x >= low && x <= high;
    };
    if (mode < Press || mode > Receive || (tool != 0 && tool != 1) ||
        !valid_axis(axis) || !range(timeout, 1, 60))
      throw std::invalid_argument("Invalid FORCE mode, frame, axis or timeout");
    if (handover()) {
      if (target != 0 || hold != 0 || travel != 0 || stroke != 0 || speed != 0 || tangent != 0)
        throw std::invalid_argument("Handover must not request arm motion");
      return;
    }
    if (!range(target, 3, 15) || !range(travel, .001, .030) || !range(speed, .001, .010))
      throw std::invalid_argument("Invalid FORCE target, travel or speed");
    if (mode == Press) {
      if (!range(hold, .1, 15) || stroke != 0 || tangent != 0)
        throw std::invalid_argument("Invalid press duration or unexpected stroke");
    } else if (!valid_axis(tangent) || std::abs(axis) == std::abs(tangent) ||
               !range(stroke, .001, .050) || hold != 0) {
      throw std::invalid_argument("Wipe requires a perpendicular axis and bounded stroke");
    }
  }
};
}  // namespace fr3
