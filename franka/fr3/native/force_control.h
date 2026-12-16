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
inline Vec cross(Vec a, Vec b) {
  return {a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]};
}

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

inline Joints nullspace_torque(const Jacobian& j, const Joints& q,
                              const Joints& q_start, const Joints& dq) noexcept {
  // Damped least-squares nullspace projector N = I - J^T (J J^T + eps I)^-1 J.
  constexpr double kEps = 1e-4;
  double l[6][6]{};
  for (int i = 0; i < 6; ++i) {
    for (int k = 0; k <= i; ++k) {
      double v = i == k ? kEps : 0;
      for (int c = 0; c < 7; ++c) v += j[6*c+i] * j[6*c+k];
      for (int c = 0; c < k; ++c) v -= l[i][c] * l[k][c];
      if (!std::isfinite(v) || (i == k && v <= 0)) return {};
      l[i][k] = i == k ? std::sqrt(v) : v / l[k][k];
    }
  }
  Joints tau0{};
  for (int i = 0; i < 7; ++i) tau0[i] = -6.0 * (q[i] - q_start[i]) - 1.0 * dq[i];
  double y[6]{}, z[6]{}, x[6]{};
  for (int r = 0; r < 6; ++r)
    for (int c = 0; c < 7; ++c) y[r] += j[6*c+r] * tau0[c];
  for (int r = 0; r < 6; ++r) {
    double s = y[r];
    for (int c = 0; c < r; ++c) s -= l[r][c] * z[c];
    z[r] = s / l[r][r];
  }
  for (int r = 5; r >= 0; --r) {
    double s = z[r];
    for (int c = r + 1; c < 6; ++c) s -= l[c][r] * x[c];
    x[r] = s / l[r][r];
  }
  Joints out{};
  for (int c = 0; c < 7; ++c) {
    double proj = 0;
    for (int r = 0; r < 6; ++r) proj += j[6*c+r] * x[r];
    const double val = tau0[c] - proj;
    out[c] = std::isfinite(val) ? std::clamp(val, -4.0, 4.0) : 0.0;
  }
  return out;
}

struct ForceFeedback {
  const char* phase = "baseline";
  double normal = 0, peak = 0, depth = 0, stroke = 0, elapsed = 0;
  Vec baseline{}, direction{};
  long long trigger_ns = 0;
  double work_seconds = 0, work_error_integral = 0;
};

class ForceControl {
 public:
  ForceControl(ForceParameters p, const Pose& initial, const Pose& tool) : p_(p), start_(initial) {
    auto axis = [&](int a) {
      Vec result{};
      const int i = std::abs(a)-1;
      result[i] = 1;
      return (a < 0 ? -1. : 1.) * (p.tool ? column(tool, i) : result);
    };
    feedback.direction = axis(p.axis);
    if (p.tangent) tangent_ = axis(p.tangent);
  }

  ForceFeedback feedback;
  bool done = false;
  const char* fault = nullptr;

  Joints damping_stop(const Joints& dq, const Joints& coriolis) const noexcept {
    Joints tau{};
    for (int i = 0; i < 7; ++i) {
      const double lim = i < 4 ? 30.0 : 8.0;
      if (std::isfinite(coriolis[i]) && std::isfinite(dq[i])) {
        tau[i] = std::clamp(coriolis[i] - 2.0 * dq[i], -lim, lim);
      } else {
        tau[i] = 0.0;
      }
    }
    return tau;
  }

  // All storage is fixed-size. Do not log, wait, allocate or call Python here.
  Joints step(double dt, const Pose& pose, const Wrench& wrench, const Jacobian& j,
              const Joints& q, const Joints& dq, const Joints& coriolis) noexcept {
    auto& f = feedback;
    bool jitter_reset = false;
    if (p_.handover()) {
      if (!(dt >= 0 && dt <= .050)) return fail("Invalid control period");
      if (dt == 0 && sampled_) return {};
      if (dt > .010) {
        stable_ = 0;
        jitter_reset = true;
      }
    } else if (!(dt >= 0 && dt <= .005) || (dt == 0 && sampled_)) {
      return fail("Invalid control period");
    }
    sampled_ = true;
    if (!has_q_start_) {
      q_start_ = q;
      has_q_start_ = true;
    }
    f.elapsed += dt;
    if (f.elapsed >= p_.timeout) return fail("Force interaction timed out");
    for (double x : pose) if (!std::isfinite(x)) return fail("Invalid pose");
    for (double x : wrench) if (!std::isfinite(x)) return fail("Invalid wrench");
    if (!usable(j)) return fail("Jacobian near singularity");
    const Vec raw{wrench[0], wrench[1], wrench[2]};
    const Vec n = f.direction;
    const Vec dx = column(pose, 3) - column(start_, 3);
    f.depth = dot(dx, n);
    f.stroke = dot(dx, tangent_);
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
    Vec rotation{};
    for (int i = 0; i < 3; ++i) {
      if (dot(column(pose, i), column(start_, i)) < .995) return fail("Orientation drift");
      rotation = rotation + .5 * cross(column(pose, i), column(start_, i));
    }

    // libfranka reports robot-on-environment force in O. For handover the
    // requested direction is the force applied by the person, hence minus.
    f.normal = dot(delta, n) * (p_.handover() ? -1 : 1);
    const Phase current = phase_;
    if (current == Baseline) {
      const double max_raw = p_.handover() ? 12.0 : 2.0;
      const double max_dx = p_.handover() ? .001 : .002;
      if (norm(raw) > max_raw || (count_ && norm(delta) > 1) || norm(dx) > max_dx)
        return fail("Unstable or preloaded baseline");
      f.baseline = f.baseline + (1.0 / ++count_) * delta;
      if (f.elapsed >= .2) {
        if (p_.handover()) {
          change(Wait);
        } else {
          depth_integral_ = 0;
          stall_time_ = 0;
          change(Approach);
        }
      }
    } else {
      phase_time_ += dt;
    }
    if (p_.handover()) {
      if (norm(dx) > .003 || norm(delta) > 10) return fail("Handover displacement or force limit");
      if (current == Wait) {
        const bool pulling = f.normal >= 3 && norm(delta) <= 8 && norm(delta + f.normal*n) <= 2;
        // Reject a sequence of jerks that only happens to stay in the band.
        if (jitter_reset || !pulling || stable_ == 0 || std::abs(f.normal - pull_start_) > 1.) {
          stable_ = 0;
          pull_start_ = f.normal;
        }
        if (pulling && !jitter_reset) stable_ += dt;
        if (stable_ >= .120) { done = true; f.phase = "triggered"; }
      }
      return {};
    }

    const Vec lateral = dx - f.depth*n;
    const double error = stroke_ref_ - f.stroke;
    if (f.depth > p_.travel || f.depth < -.003 ||
        norm(lateral - stroke_ref_*tangent_) > .006 || f.stroke > p_.stroke+.003)
      return fail("Force travel or tracking limit");
    const double max_lateral_force =
        (p_.mode == ForceParameters::Wipe) ? std::max(8.0, 0.8 * p_.target + 2.0) : 8.0;
    if (norm(delta - f.normal*n) > max_lateral_force || f.normal < -3)
      return fail("Unexpected contact direction");

    const double vn = dot(n, v);
    double normal_command = -1200*f.depth;
    if (current == Baseline) {
      depth_integral_ = std::clamp(depth_integral_ + dt * 400.0 * (-f.depth), -3.0, 3.0);
      normal_command = std::clamp(-1200.0 * f.depth + depth_integral_, -4.0, 4.0);
    } else if (current == Approach) {
      // A moving spring with bounded integral overcomes static friction safely.
      depth_ref_ = std::min(p_.travel, depth_ref_ + dt*p_.speed);
      depth_integral_ = std::clamp(depth_integral_ + dt * 400.0 * (depth_ref_ - f.depth), -4.0, 4.0);
      normal_command = std::clamp(1200.0 * (depth_ref_ - f.depth) + depth_integral_, -4.0, 8.0);
      if (f.normal >= 1.5) {
        contact_ = f.depth;
        ramp_start_ = std::clamp(normal_command, 0.0, 8.0);
        integral_ = 0;
        change(Regulate);
      } else if (depth_ref_ >= p_.travel) {
        stall_time_ += dt;
        if (f.depth >= p_.travel - .0008 || stall_time_ >= .5)
          return fail("No contact within travel");
      }
    } else if (current == Regulate || current == Work) {
      if (f.normal < .6 || f.depth > contact_+.006) return fail("Contact lost");
      const double goal = p_.target;
      const double ramp = std::min(1., phase_time_/.4);
      const double demand = current == Work ? goal : ramp_start_ + ramp*(goal-ramp_start_);
      integral_ = std::clamp(integral_ + dt*1.5*(demand-f.normal), -4., 4.);
      normal_command = std::clamp(demand + .25*(demand-f.normal) + integral_, 0., 20.);
      const bool tracking = std::abs(goal-f.normal) <= std::max(1., .15*goal);
      stable_ = tracking ? stable_+dt : 0;
      if (current == Regulate) {
        if (ramp >= 1 && stable_ >= .1) {
          tangent_integral_ = 0;
          change(Work);
        }
      } else {
        f.work_seconds += dt;
        f.work_error_integral += dt*std::abs(goal-f.normal);
        if (p_.mode == ForceParameters::Wipe) {
          if (tracking) stroke_ref_ = std::min(p_.stroke, stroke_ref_ + dt * p_.speed);
          tangent_integral_ = std::clamp(tangent_integral_ + dt * 800.0 * (stroke_ref_ - f.stroke), -8.0, 8.0);
        }
        const bool complete = p_.mode == ForceParameters::Press
            ? stable_ >= p_.hold
            : stroke_ref_ >= p_.stroke && std::abs(error) < .0015 && stable_ >= .1;
        if (complete) {
          ramp_start_ = normal_command;
          tangent_ramp_start_ = tangent_integral_;
          depth_ref_ = f.depth;
          change(Unload);
        }
      }
    } else if (current == Unload) {
      const double fade = std::max(0., 1 - phase_time_/.3);
      normal_command = ramp_start_ * fade;
      tangent_integral_ = tangent_ramp_start_ * fade;
      if (phase_time_ >= .3) {
        depth_ref_ = f.depth;
        depth_integral_ = 0;
        tangent_integral_ = 0;
        change(Retreat);
      }
    } else if (current == Retreat) {
      depth_ref_ = std::max(0., depth_ref_-dt*p_.speed);
      depth_integral_ = std::clamp(depth_integral_ + dt * 500.0 * (depth_ref_ - f.depth), -6.0, 6.0);
      normal_command = std::clamp(1200.0 * (depth_ref_ - f.depth) + depth_integral_, -8.0, 8.0);
      const bool clear = depth_ref_ == 0 && std::abs(f.depth) < .0015 &&
                         std::abs(f.normal) < 1 && norm(v) < .005;
      stable_ = clear ? stable_+dt : 0;
      done = stable_ >= .1;
    }
    // Cartesian impedance at K plus damped nullspace posture holding.
    // The SDK compensates gravity and limits torque rate.
    const Vec force = normal_command*n + 1500*(stroke_ref_*tangent_-lateral) +
                      tangent_integral_*tangent_ - 100*v - 60*vn*n;
    const Vec moment = 35*rotation - 6*omega;
    const Joints tau_null = nullspace_torque(j, q, q_start_, dq);
    Joints tau{};
    for (int i = 0; i < 7; ++i) {
      tau[i] = coriolis[i] - 1.5*dq[i] + tau_null[i];
      for (int k = 0; k < 3; ++k)
        tau[i] += j[6*i+k]*force[k] + j[6*i+3+k]*moment[k];
      if (!(std::abs(tau[i]) <= (i < 4 ? 30. : 8.))) return fail("Torque command limit");
    }
    return tau;
  }

 private:
  enum Phase { Baseline, Wait, Approach, Regulate, Work, Unload, Retreat };
  void change(Phase next) {
    static constexpr const char* names[]{"baseline","waiting","approach","regulate","work","unload","retreat"};
    phase_ = next;
    feedback.phase = names[next];
    phase_time_ = stable_ = 0;
  }
  Joints fail(const char* message) { fault = message; return {}; }

  ForceParameters p_;
  Pose start_;
  Joints q_start_{};
  bool has_q_start_ = false;
  Vec tangent_{};
  Phase phase_ = Baseline;
  int count_ = 0;
  bool sampled_ = false;
  double phase_time_ = 0, stable_ = 0, integral_ = 0, contact_ = 0;
  double depth_integral_ = 0, tangent_integral_ = 0, tangent_ramp_start_ = 0, stall_time_ = 0;
  double depth_ref_ = 0, stroke_ref_ = 0, ramp_start_ = 0, pull_start_ = 0;
};
}  // namespace fr3
