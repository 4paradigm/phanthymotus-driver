#pragma once

#include "joint_motion.h"

namespace fr3 {
using Vec = std::array<double, 3>;
using Pose = std::array<double, 16>;
using Jacobian = std::array<double, 42>;
using Wrench = std::array<double, 6>;

inline Vec operator+(Vec a, Vec b) { return {a[0]+b[0], a[1]+b[1], a[2]+b[2]}; }
inline Vec operator-(Vec a, Vec b) { return {a[0]-b[0], a[1]-b[1], a[2]-b[2]}; }
inline Vec operator*(double k, Vec a) { return {k*a[0], k*a[1], k*a[2]}; }
inline double dot(Vec a, Vec b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
inline double norm(Vec a) { return std::sqrt(dot(a, a)); }
inline Vec column(const Pose& p, int i) { return {p[4*i], p[4*i+1], p[4*i+2]}; }

// Cholesky of J J^T - s^2 I tests that every singular value exceeds s.
// Conservative engineering threshold in the SDK's mixed m/rad coordinates.
inline bool usable(const Jacobian& j) {
  double l[6][6]{};
  for (int i = 0; i < 6; ++i) {
    for (int k = 0; k <= i; ++k) {
      double v = i == k ? -.02 * .02 : 0;
      for (int a = 0; a < 7; ++a) v += j[6*a+i] * j[6*a+k];
      for (int a = 0; a < k; ++a) v -= l[i][a] * l[k][a];
      if (!std::isfinite(v) || (i == k && v <= 0)) return false;
      l[i][k] = i == k ? std::sqrt(v) : v / l[k][k];
    }
  }
  return true;
}

struct ForceFeedback {
  const char* phase = "baseline";
  double normal = 0, peak = 0, elapsed = 0;
  Vec baseline{}, direction{};
  long long trigger_ns = 0;
};

class ForceControl {
 public:
  ForceControl(ForceParameters p, const Pose& initial, const Pose& tool) : p_(p), start_(initial) {
    Vec result{};
    const int i = std::abs(p.axis) - 1;
    result[i] = 1;
    feedback.direction = (p.axis < 0 ? -1. : 1.) * (p.tool ? column(tool, i) : result);
  }

  ForceFeedback feedback;
  bool done = false;
  const char* fault = nullptr;

  // All storage is fixed-size. Do not log, wait, allocate or call Python here.
  void step(double dt, const Pose& pose, const Wrench& wrench, const Jacobian& j,
            const Joints& q, const Joints& dq) noexcept {
    auto& f = feedback;
    bool jitter_reset = false;
    if (!(dt >= 0 && dt <= .050)) return fail("Invalid control period");
    if (dt == 0 && sampled_) return;
    if (dt > .010) {
      stable_ = 0;
      jitter_reset = true;
    }
    sampled_ = true;
    f.elapsed += dt;
    if (f.elapsed >= p_.timeout) return fail("Force interaction timed out");
    for (double x : pose) if (!std::isfinite(x)) return fail("Invalid pose");
    for (double x : wrench) if (!std::isfinite(x)) return fail("Invalid wrench");
    if (!usable(j)) return fail("Jacobian near singularity");
    const Vec raw{wrench[0], wrench[1], wrench[2]};
    const Vec n = f.direction;
    const Vec dx = column(pose, 3) - column(start_, 3);
    const Vec delta = raw - f.baseline;
    f.peak = std::max({f.peak, norm(raw), norm(delta)});
    if (f.peak >= 25) return fail("25 N force limit");
    if (norm({wrench[3], wrench[4], wrench[5]}) >= 4) return fail("External moment limit");
    Wrench twist{};
    for (int i = 0; i < 7; ++i) {
      if (!(q[i] >= kLower[i]+.04 && q[i] <= kUpper[i]-.04 && std::abs(dq[i]) <= .35))
        return fail("Joint position or speed limit");
      for (int a = 0; a < 6; ++a) twist[a] += j[6*i+a] * dq[i];
    }
    const Vec v{twist[0], twist[1], twist[2]}, omega{twist[3], twist[4], twist[5]};
    if (norm(v) > .030 || norm(omega) > .25) return fail("Cartesian speed limit");
    for (int i = 0; i < 3; ++i) {
      if (dot(column(pose, i), column(start_, i)) < .995) return fail("Orientation drift");
    }

    // libfranka reports robot-on-environment force in O. For handover the
    // requested direction is the force applied by the person, hence minus.
    f.normal = -dot(delta, n);
    if (phase_ == Baseline) {
      if (norm(raw) > 12.0 || (count_ && norm(delta) > 1) || norm(dx) > .001)
        return fail("Unstable or preloaded baseline");
      f.baseline = f.baseline + (1.0 / ++count_) * delta;
      if (f.elapsed >= .2) change(Wait);
      return;
    }
    if (norm(dx) > .003 || norm(delta) > 10) return fail("Handover displacement or force limit");
    const bool pulling = f.normal >= 3 && norm(delta) <= 8 && norm(delta + f.normal*n) <= 2;
    // Reject a sequence of jerks that only happens to stay in the band.
    if (jitter_reset || !pulling || stable_ == 0 || std::abs(f.normal - pull_start_) > 1.) {
      stable_ = 0;
      pull_start_ = f.normal;
    }
    if (pulling && !jitter_reset) stable_ += dt;
    if (stable_ >= .120) {
      done = true;
      f.phase = "triggered";
    }
  }

 private:
  enum Phase { Baseline, Wait };
  void change(Phase next) {
    static constexpr const char* names[]{"baseline", "waiting"};
    phase_ = next;
    feedback.phase = names[next];
    stable_ = 0;
  }
  void fail(const char* message) { fault = message; }

  ForceParameters p_;
  Pose start_;
  Phase phase_ = Baseline;
  int count_ = 0;
  bool sampled_ = false;
  double stable_ = 0, pull_start_ = 0;
};
}  // namespace fr3
