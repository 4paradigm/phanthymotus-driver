#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <memory>
#include <functional>

namespace fr3 {
using Joints = std::array<double, 7>;
// FR3 limits from resource/fr3.urdf; keep a small distance from hard limits.
constexpr Joints kLower{-2.9007, -1.8361, -2.9007, -3.077, -2.8763, 0.4398, -3.0508};
constexpr Joints kUpper{2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508};
constexpr double kLimitMargin = 0.01;
constexpr double kMinSpeed = 0.0017453292519943296;  // 0.1 degree/s
constexpr double kMaxSpeed = 0.17453292519943295;    // 10 degrees/s
constexpr double kMaxServoSpeed = 1.5;               // rad/s
constexpr double kMinServoWatchdog = 0.05;           // seconds
constexpr double kMaxServoWatchdog = 5.0;            // seconds

struct TimedSegment {
  double end{};
  std::array<Joints, 6> controls{};
};

struct Command {
  std::string action;
  std::string id;
  double speed = 0.0;
  double tolerance = 0.0;
  double timeout = 0.0;
  double watchdog = 0.25;
  Joints target{};
  std::vector<Joints> path;
  std::vector<TimedSegment> timed;
};

inline bool valid_id(const std::string& id) {
  return !id.empty() && id.size() <= 64 &&
         std::all_of(id.begin(), id.end(), [](unsigned char c) {
           return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                  (c >= '0' && c <= '9') || c == '_' || c == '-';
         });
}

inline void validate_joints(const Joints& joints) {
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (!std::isfinite(joints[i]) || joints[i] < kLower[i] + kLimitMargin ||
        joints[i] > kUpper[i] - kLimitMargin) {
      throw std::invalid_argument("J" + std::to_string(i + 1) +
                                  " is outside FR3 joint limits (0.01 rad margin)");
    }
  }
}

inline Command parse_command(const std::string& line) {
  std::istringstream input(line);
  input.imbue(std::locale::classic());
  Command command;
  input >> command.action;
  if (command.action != "QUIT") {
    if (!(input >> command.id) || !valid_id(command.id)) {
      throw std::invalid_argument("Invalid command ID");
    }
  }
  if (command.action == "MOVE" || command.action == "PATH" || command.action == "TIMED") {
    if (!(input >> command.speed >> command.tolerance >> command.timeout)) {
      throw std::invalid_argument("MOVE requires speed, tolerance and timeout");
    }
    if (command.action == "PATH") {
      int count = 0;
      if (!(input >> count) || count < 2 || count > 21)
        throw std::invalid_argument("PATH requires 2 to 21 control points");
      command.path.resize(count);
      for (auto& point : command.path) {
        for (auto& q : point)
          if (!(input >> q)) throw std::invalid_argument("Incomplete PATH control point");
        validate_joints(point);
      }
      command.target = command.path.back();
    } else if (command.action == "TIMED") {
      int count = 0;
      if (!(input >> count) || count < 1 || count > 512)
        throw std::invalid_argument("TIMED requires 1 to 512 segments");
      double previous = 0.0;
      command.timed.resize(count);
      for (auto& segment : command.timed) {
        if (!(input >> segment.end) || !std::isfinite(segment.end) || segment.end - previous < 0.001)
          throw std::invalid_argument("Invalid TIMED segment time");
        previous = segment.end;
        for (auto& point : segment.controls) {
          for (auto& q : point)
            if (!(input >> q)) throw std::invalid_argument("Incomplete TIMED control point");
          validate_joints(point);
        }
      }
      command.target = command.timed.back().controls.back();
    } else for (auto& q : command.target) {
      if (!(input >> q)) throw std::invalid_argument("MOVE requires seven joint angles in radians");
    }
    if (!std::isfinite(command.speed) || command.speed < kMinSpeed || (command.action == "MOVE" && command.speed > kMaxSpeed))
      throw std::invalid_argument("Invalid joint speed (MOVE: 0.1–10 deg/s; PATH: at least 0.1 deg/s)");
    if (!std::isfinite(command.tolerance) || command.tolerance <= 0 ||
        command.tolerance > 0.017453292519943295)
      throw std::invalid_argument("Tolerance must be positive and at most one degree (in radians)");
    if (!std::isfinite(command.timeout) || command.timeout < 1 || command.timeout > 600)
      throw std::invalid_argument("Timeout must be 1 to 600 seconds");
    validate_joints(command.target);
  } else if (command.action == "SERVO_START") {
    if (!(input >> command.speed >> command.watchdog)) {
      throw std::invalid_argument("SERVO_START requires max_speed and watchdog_s");
    }
    if (!std::isfinite(command.speed) || command.speed < kMinSpeed || command.speed > kMaxServoSpeed) {
      throw std::invalid_argument("SERVO_START speed must be in [0.1 deg/s, 1.5 rad/s]");
    }
    if (!std::isfinite(command.watchdog) || command.watchdog < kMinServoWatchdog ||
        command.watchdog > kMaxServoWatchdog) {
      throw std::invalid_argument("SERVO_START watchdog_s must be in [0.05, 5.0]");
    }
  } else if (command.action == "SERVO_TARGET") {
    for (auto& q : command.target) {
      if (!(input >> q)) throw std::invalid_argument("SERVO_TARGET requires seven joint angles in radians");
    }
    validate_joints(command.target);
  } else if (command.action != "STOP" && command.action != "QUIT") {
    throw std::invalid_argument("Unknown command");
  }
  std::string extra;
  if (input >> extra) throw std::invalid_argument("Unexpected trailing command data");
  return command;
}

// Seventh-order monotonic blend: velocity, acceleration and jerk all vanish at
// both ends. Conservative analytic maxima bound each joint to speed, 0.3 rad/s²
// and 1 rad/s³. The SDK's rate limiter remains enabled as a second boundary.
class Trajectory {
 public:
  Trajectory(const Joints& start, const Command& command) : start_(start), goal_(command.target) {
    validate_joints(start);
    validate_joints(goal_);
    double distance = 0.0;
    for (std::size_t i = 0; i < 7; ++i)
      distance = std::max(distance, std::abs(goal_[i] - start_[i]));
    duration_ = std::max({1.0, 2.1875 * distance / command.speed,
                          std::sqrt(7.514 * distance / 0.3), std::cbrt(52.5 * distance)});
    if (duration_ + 2.0 > command.timeout)
      throw std::invalid_argument("Trajectory exceeds timeout at the selected speed");
  }

  Joints at(double elapsed) const noexcept {
    const double t = std::clamp(elapsed / duration_, 0.0, 1.0);
    const double blend = t * t * t * t * (35.0 + t * (-84.0 + t * (70.0 - 20.0 * t)));
    Joints result{};
    for (std::size_t i = 0; i < 7; ++i) result[i] = start_[i] + (goal_[i] - start_[i]) * blend;
    return result;
  }
  double duration() const noexcept { return duration_; }

 private:
  Joints start_, goal_;
  double duration_;
};

// libfranka's position-dependent joint velocity limits (computeUpper/Lower
// LimitsJointVelocity). Optional so the trajectory maths can be tested alone.
using VelocityLimits = std::function<Joints(const Joints&)>;

// Execute the same quintic Bernstein polynomials checked by the planner.
class TimedTrajectory {
  static constexpr double kAccelerationLimit = 10.0;  // FR3 FCI, rad/s²
  static constexpr double kJerkLimit = 5000.0;  // FR3 FCI, rad/s³

 public:
  TimedTrajectory(const Joints& start, const Command& command,
                  VelocityLimits upper = {}, VelocityLimits lower = {})
      : segments_(command.timed), lead_(start, lead_command(command)) {
    const auto& first = segments_.front().controls.front();
    const auto& last = segments_.back().controls.back();
    double previous = 0.0;
    Joints p = first, v{}, a{};
    for (const auto& segment : segments_) {
      const auto& c = segment.controls;
      const double dt = segment.end - previous;
      // The caller's speed is a request, not a physical bound. A segment stays
      // in its control-point hull and its velocity in the hull of the
      // derivative control points, so checking those against the limits at
      // the hull edge nearest each joint limit bounds the whole segment.
      Joints positive{}, negative{};
      if (upper && lower) {
        Joints lo = c.front(), hi = c.front();
        for (const auto& point : c)
          for (size_t j = 0; j < 7; ++j) {
            lo[j] = std::min(lo[j], point[j]);
            hi[j] = std::max(hi[j], point[j]);
          }
        positive = upper(hi);
        negative = lower(lo);
      }
      for (size_t j = 0; j < 7; ++j) {
        if (std::abs(start[j] - first[j]) > .001 ||
            std::abs(c[0][j] - p[j]) > 1e-8 ||
            std::abs(5 * (c[1][j] - c[0][j]) / dt - v[j]) > 1e-6 ||
            std::abs(20 * (c[2][j] - 2*c[1][j] + c[0][j]) / (dt*dt) - a[j]) > 1e-4)
          throw std::invalid_argument("TIMED start or segment derivatives are discontinuous");
        for (size_t k = 0; k < 5; ++k) {
          const double velocity = 5 * (c[k+1][j] - c[k][j]) / dt;
          if (std::abs(velocity) > command.speed * 1.001)
            throw std::invalid_argument("TIMED joint velocity exceeds requested speed");
          if (upper && lower && (!std::isfinite(positive[j]) || !std::isfinite(negative[j]) ||
                                 velocity > positive[j] || velocity < negative[j]))
            throw std::invalid_argument("TIMED joint velocity exceeds FR3 joint velocity limit");
        }
        for (size_t k = 0; k < 4; ++k)
          if (std::abs(20 * (c[k+2][j] - 2*c[k+1][j] + c[k][j]) / (dt*dt)) >= kAccelerationLimit)
            throw std::invalid_argument("TIMED joint acceleration exceeds limit");
        for (size_t k = 0; k < 3; ++k)
          if (std::abs(60 * (c[k+3][j] - 3*c[k+2][j] + 3*c[k+1][j] - c[k][j]) / (dt*dt*dt)) >= kJerkLimit)
            throw std::invalid_argument("TIMED joint jerk exceeds limit");
        p[j] = c[5][j];
        v[j] = 5 * (c[5][j] - c[4][j]) / dt;
        a[j] = 20 * (c[5][j] - 2*c[4][j] + c[3][j]) / (dt*dt);
      }
      previous = segment.end;
    }
    for (size_t j = 0; j < last.size(); ++j)
      if (std::abs(v[j]) > 1e-6 || std::abs(a[j]) > 1e-4)
        throw std::invalid_argument("TIMED endpoint must be stationary");
    if (duration() + 2.0 > command.timeout)
      throw std::invalid_argument("TIMED trajectory exceeds timeout");
  }

  Joints at(double elapsed) const noexcept {
    if (elapsed < lead_.duration()) return lead_.at(elapsed);
    elapsed -= lead_.duration();
    const auto it = std::upper_bound(segments_.begin(), segments_.end(), elapsed,
        [](double time, const TimedSegment& segment) { return time < segment.end; });
    if (it == segments_.end()) return segments_.back().controls.back();
    const double start = it == segments_.begin() ? 0.0 : (it-1)->end;
    const double t = (elapsed - start) / (it->end - start);
    auto c = it->controls;
    for (size_t n = c.size()-1; n > 0; --n)
      for (size_t k = 0; k < n; ++k)
        for (size_t j = 0; j < c[k].size(); ++j)
          c[k][j] += t * (c[k+1][j] - c[k][j]);
    return c.front();
  }

  double duration() const noexcept { return lead_.duration() + segments_.back().end; }

 private:
  static Command lead_command(const Command& original) {
    Command lead;
    lead.target = original.timed.front().controls.front();
    lead.speed = original.speed;
    lead.timeout = original.timeout;
    return lead;
  }

  const std::vector<TimedSegment>& segments_;
  Trajectory lead_;
};

// Uniform cubic B-spline. Repeated end points give zero start/end velocity
// and acceleration. The curve stays in each four-point convex hull.
class PathTrajectory {
 public:
  PathTrajectory(const Joints& start, const Command& command,
                 VelocityLimits upper = {}, VelocityLimits lower = {}) {
    if (command.path.empty()) {
      single_ = true;
      single_path_ = std::make_unique<Trajectory>(start, command);
      return;
    }
    for (std::size_t j = 0; j < 7; ++j)
      if (std::abs(start[j]-command.path.front()[j]) > 0.001)
        throw std::invalid_argument("PATH start differs from desired robot position");
    points_.push_back(command.path.front());
    points_.push_back(command.path.front());
    points_.insert(points_.end(), command.path.begin(), command.path.end());
    points_.push_back(command.path.back());
    points_.push_back(command.path.back());
    double velocity = 0, acceleration = 0, jerk = 0;
    for (std::size_t i = 1; i < points_.size(); ++i)
      for (std::size_t j = 0; j < 7; ++j) {
        velocity = std::max(velocity, std::abs(points_[i][j]-points_[i-1][j]));
        if (i >= 2) acceleration = std::max(acceleration,
          std::abs(points_[i][j]-2*points_[i-1][j]+points_[i-2][j]));
        if (i >= 3) jerk = std::max(jerk,
          std::abs(points_[i][j]-3*points_[i-1][j]+3*points_[i-2][j]-points_[i-3][j]));
      }
    interval_ = std::max({.05, velocity/command.speed,
                         std::sqrt(acceleration/.15), std::cbrt(jerk/.5)});
    if (upper && lower) {
      for (std::size_t i = 0; i + 3 < points_.size(); ++i) {
        Joints lo{}, hi{};
        for (std::size_t j = 0; j < 7; ++j) {
          auto bounds = {points_[i][j], points_[i+1][j], points_[i+2][j], points_[i+3][j]};
          lo[j] = std::min(bounds);
          hi[j] = std::max(bounds);
        }
        // Spline positions lie in the control-point hull. The directional
        // velocity limit is tightest on the hull edge nearest the joint limit.
        const auto positive = upper(hi);
        const auto negative = lower(lo);
        for (std::size_t k = i; k < i + 3; ++k)
          for (std::size_t j = 0; j < 7; ++j) {
            const double step = points_[k+1][j] - points_[k][j];
            if (step == 0) continue;
            const double limit = step > 0 ? positive[j] : -negative[j];
            if (!std::isfinite(limit) || limit <= 0)
              throw std::invalid_argument("PATH reaches a joint position with no velocity allowance");
            interval_ = std::max(interval_, std::abs(step) / limit);
          }
      }
    }
    duration_ = interval_*(points_.size()-3);
    if (duration_+2 > command.timeout)
      throw std::invalid_argument("PATH exceeds timeout at the selected speed");
  }
  Joints at(double elapsed) const noexcept {
    if (single_) return single_path_->at(elapsed);
    if (elapsed >= duration_) return points_.back();
    const double scaled = std::max(0.0, elapsed)/interval_;
    const auto i = static_cast<std::size_t>(scaled);
    const double u = scaled-i;
    const double weights[4] = {std::pow(1-u,3)/6, (3*u*u*u-6*u*u+4)/6,
                               (-3*u*u*u+3*u*u+3*u+1)/6, u*u*u/6};
    Joints result{};
    for (std::size_t j=0;j<7;++j)
      for (std::size_t k=0;k<4;++k) result[j]+=weights[k]*points_[i+k][j];
    return result;
  }
  double duration() const noexcept { return single_ ? single_path_->duration() : duration_; }
 private:
  bool single_ = false;
  std::unique_ptr<Trajectory> single_path_;
  std::vector<Joints> points_;
  double interval_ = 0, duration_ = 0;
};

// C2-continuous jerk-limited 1 kHz streaming tracker for motus.control/1 servo.
// Guarantees continuous position, velocity and acceleration on every 1 ms tick,
// smoothly decelerates to rest on watchdog expiry or stop, and enforces FR3
// joint limits on every output.
class ServoTracker {
 public:
  ServoTracker(const Joints& initial, double max_speed,
               double max_acc = 2.0, double max_jerk = 40.0)
      : q_(initial), max_speed_(max_speed), max_acc_(max_acc), max_jerk_(max_jerk) {
    validate_joints(initial);
    if (!std::isfinite(max_speed) || max_speed < kMinSpeed || max_speed > kMaxServoSpeed)
      throw std::invalid_argument("Invalid ServoTracker max_speed");
  }

  Joints step(const Joints& target, double dt) noexcept {
    if (dt <= 0.0) return q_;
    const double kp = 12.0;
    const double kd = 2.0 * std::sqrt(kp);
    for (std::size_t i = 0; i < 7; ++i) {
      const double lo = kLower[i] + kLimitMargin;
      const double hi = kUpper[i] - kLimitMargin;
      const double goal = std::clamp(target[i], lo, hi);
      const double desired_v = std::clamp(kp * (goal - q_[i]), -max_speed_, max_speed_);
      const double desired_a = std::clamp(kd * (desired_v - v_[i]), -max_acc_, max_acc_);
      const double max_da = max_jerk_ * dt;
      a_[i] = std::clamp(desired_a, a_[i] - max_da, a_[i] + max_da);
      v_[i] = std::clamp(v_[i] + a_[i] * dt, -max_speed_, max_speed_);
      const double next_q = q_[i] + v_[i] * dt;
      if (next_q <= lo) {
        q_[i] = lo;
        v_[i] = std::max(0.0, v_[i]);
        a_[i] = std::max(0.0, a_[i]);
      } else if (next_q >= hi) {
        q_[i] = hi;
        v_[i] = std::min(0.0, v_[i]);
        a_[i] = std::min(0.0, a_[i]);
      } else {
        q_[i] = next_q;
      }
    }
    return q_;
  }

  Joints hold(double dt) noexcept {
    if (dt <= 0.0) return q_;
    const double max_da = max_jerk_ * dt;
    auto stop_dv = [&](double mag_a) noexcept {
      // Total velocity shed if we apply |a| = mag_a on this tick and then ramp
      // |a| down to 0 by max_da per tick.
      return mag_a * dt + (mag_a * mag_a) / (2.0 * max_jerk_);
    };
    for (std::size_t i = 0; i < 7; ++i) {
      const double lo = kLower[i] + kLimitMargin;
      const double hi = kUpper[i] - kLimitMargin;
      const double prev_v = v_[i];
      const double prev_a = a_[i];
      if (prev_v == 0.0) {
        a_[i] = std::clamp(0.0, prev_a - max_da, prev_a + max_da);
        v_[i] = 0.0;
        continue;
      }
      const double dir = (prev_v > 0.0) ? 1.0 : -1.0;
      const double speed = std::abs(prev_v);
      // braking_a > 0 means acceleration is opposing motion; < 0 means still accelerating.
      const double braking_a = -dir * prev_a;
      double next_braking_a = 0.0;
      if (braking_a < 0.0) {
        // Still accelerating in the direction of motion: ramp acceleration toward braking.
        next_braking_a = std::min(max_acc_, braking_a + max_da);
      } else {
        const double harder = std::min(max_acc_, braking_a + max_da);
        if (speed >= stop_dv(harder)) {
          next_braking_a = harder;
        } else if (speed >= stop_dv(braking_a)) {
          next_braking_a = braking_a;
        } else {
          // Unwind braking smoothly toward 0, or land exactly on v == 0 if within max_da.
          const double exact_stop_a = speed / dt;
          if (std::abs(exact_stop_a - braking_a) <= max_da) {
            next_braking_a = exact_stop_a;
          } else {
            next_braking_a = std::max(0.0, braking_a - max_da);
          }
        }
      }
      a_[i] = -dir * next_braking_a;
      double next_v = std::clamp(prev_v + a_[i] * dt, -max_speed_, max_speed_);
      if ((prev_v > 0.0 && next_v <= 0.0) || (prev_v < 0.0 && next_v >= 0.0)) {
        next_v = 0.0;
      }
      v_[i] = next_v;
      q_[i] = std::clamp(q_[i] + v_[i] * dt, lo, hi);
    }
    return q_;
  }

  bool is_stationary(double v_eps = 1e-3, double a_eps = 5e-2) const noexcept {
    for (std::size_t i = 0; i < 7; ++i) {
      if (std::abs(v_[i]) > v_eps || std::abs(a_[i]) > a_eps) return false;
    }
    return true;
  }

  const Joints& position() const noexcept { return q_; }

 private:
  Joints q_{}, v_{}, a_{};
  double max_speed_, max_acc_, max_jerk_;
};

// Wait-free single-producer (input thread), single-consumer (1 kHz RT thread)
// triple buffer for servo target handoff.
// At every instant {write_idx_, read_idx_, shared_ >> 1} is a permutation of
// {0, 1, 2}: store() and load() never access the same Slot concurrently, so
// payload accesses are 100% data-race-free under the C++ memory model without locks.
class ServoSlot {
 public:
  using Clock = std::chrono::steady_clock;

  void store(const Joints& target, Clock::time_point updated) noexcept {
    const std::uint64_t next_seq = latest_seq_.load(std::memory_order_relaxed) + 1;
    Slot& slot = slots_[write_idx_];
    slot.target = target;
    slot.updated = updated;
    slot.seq = next_seq;
    // Publish write_idx_ with has_new=1 (bit 0) and acquire the previous spare slot.
    const std::uint8_t prev = shared_.exchange(
        static_cast<std::uint8_t>((write_idx_ << 1) | 1U),
        std::memory_order_acq_rel);
    write_idx_ = static_cast<std::uint8_t>(prev >> 1);
    latest_seq_.store(next_seq, std::memory_order_release);
  }

  std::uint64_t sequence() const noexcept {
    return latest_seq_.load(std::memory_order_acquire);
  }

  bool load(Joints& target, Clock::time_point& updated, std::uint64_t& seq) noexcept {
    if (shared_.load(std::memory_order_acquire) & 1U) {
      const std::uint8_t prev = shared_.exchange(
          static_cast<std::uint8_t>((read_idx_ << 1) | 0U),
          std::memory_order_acq_rel);
      read_idx_ = static_cast<std::uint8_t>(prev >> 1);
    }
    const Slot& slot = slots_[read_idx_];
    if (slot.seq == 0) return false;
    target = slot.target;
    updated = slot.updated;
    seq = slot.seq;
    return true;
  }

 private:
  struct Slot {
    Joints target{};
    Clock::time_point updated{};
    std::uint64_t seq{0};
  };

  std::array<Slot, 3> slots_{};
  std::uint8_t write_idx_{0};
  std::uint8_t read_idx_{1};
  std::atomic<std::uint8_t> shared_{static_cast<std::uint8_t>((2U << 1) | 0U)};
  std::atomic<std::uint64_t> latest_seq_{0};
};

inline double max_error(const Joints& actual, const Joints& target) {
  double result = 0.0;
  for (std::size_t i = 0; i < 7; ++i) {
    if (!std::isfinite(actual[i]) || !std::isfinite(target[i]))
      throw std::runtime_error("Non-finite robot state");
    result = std::max(result, std::abs(actual[i] - target[i]));
  }
  return result;
}
}  // namespace fr3
