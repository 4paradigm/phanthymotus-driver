#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

namespace fr3 {

using Twist = std::array<double, 6>;  // [vx, vy, vz, wx, wy, wz] in base frame

// Initial conservative safety ceilings & slew bounds pending FR3 real-hardware validation:
// - 0.25 m/s linear, 0.80 rad/s angular: ISO/TS 15066 low-speed human-proximity ceiling
// - 0.8 m/s^2 linear, 2.5 rad/s^2 angular: <= 320 ms smooth ramp-down without libfranka reflex
// - 150 ms watchdog: 7.5 missed frames at the 50 Hz DualSense publish rate
constexpr double kHardMaxLinearVel = 0.25;    // m/s hard ceiling
constexpr double kHardMaxAngularVel = 0.80;   // rad/s hard ceiling
constexpr double kMaxLinearAccel = 0.8;       // m/s^2 slew rate limit
constexpr double kMaxAngularAccel = 2.5;      // rad/s^2 slew rate limit
constexpr double kDefaultWatchdogMs = 150.0;  // ms before smooth ramp to zero
constexpr double kMinWatchdogMs = 10.0;
constexpr double kMaxWatchdogMs = 500.0;
constexpr double kCartVelZeroEps = 1e-6;

inline bool valid_cart_id(const std::string& id) {
  return !id.empty() && id.size() <= 64 &&
         std::all_of(id.begin(), id.end(), [](unsigned char c) {
           return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                  (c >= '0' && c <= '9') || c == '_' || c == '-';
         });
}

enum class CartVelAction { kNone, kStart, kUpdate, kStop };

struct CartVelCommand {
  CartVelAction action = CartVelAction::kNone;
  std::string id;
  double max_lin = 0.0;
  double max_ang = 0.0;
  double watchdog_ms = kDefaultWatchdogMs;
  Twist velocity{};
};

inline bool is_cart_vel_line(const std::string& line) {
  std::istringstream input(line);
  input.imbue(std::locale::classic());
  std::string verb;
  if (!(input >> verb)) return false;
  return verb == "CART_VEL_START" || verb == "CART_VEL" || verb == "CART_VEL_STOP";
}

inline Twist clamp_twist(const Twist& raw, double max_lin, double max_ang) {
  if (!std::isfinite(max_lin) || max_lin <= 0.0 || max_lin > kHardMaxLinearVel) {
    throw std::invalid_argument("max_lin must be in (0, 0.25] m/s");
  }
  if (!std::isfinite(max_ang) || max_ang <= 0.0 || max_ang > kHardMaxAngularVel) {
    throw std::invalid_argument("max_ang must be in (0, 0.80] rad/s");
  }
  Twist out{};
  for (std::size_t i = 0; i < 6; ++i) {
    if (!std::isfinite(raw[i])) {
      throw std::invalid_argument("Cartesian velocity component must be finite");
    }
    const double bound = i < 3 ? max_lin : max_ang;
    out[i] = std::clamp(raw[i], -bound, bound);
  }
  return out;
}

inline CartVelCommand parse_cart_vel_command(const std::string& line) {
  std::istringstream input(line);
  input.imbue(std::locale::classic());
  std::string verb;
  if (!(input >> verb)) {
    throw std::invalid_argument("Empty Cartesian velocity command");
  }
  CartVelCommand cmd;
  if (verb == "CART_VEL_START") {
    cmd.action = CartVelAction::kStart;
    if (!(input >> cmd.id) || !valid_cart_id(cmd.id)) {
      throw std::invalid_argument("Invalid CART_VEL_START command ID");
    }
    if (!(input >> cmd.max_lin >> cmd.max_ang >> cmd.watchdog_ms)) {
      throw std::invalid_argument(
          "CART_VEL_START requires id, max_lin_m_s, max_ang_rad_s, watchdog_ms");
    }
    if (!std::isfinite(cmd.max_lin) || cmd.max_lin <= 0.0 || cmd.max_lin > kHardMaxLinearVel) {
      throw std::invalid_argument("CART_VEL_START max_lin_m_s must be in (0, 0.25]");
    }
    if (!std::isfinite(cmd.max_ang) || cmd.max_ang <= 0.0 || cmd.max_ang > kHardMaxAngularVel) {
      throw std::invalid_argument("CART_VEL_START max_ang_rad_s must be in (0, 0.80]");
    }
    if (!std::isfinite(cmd.watchdog_ms) || cmd.watchdog_ms < kMinWatchdogMs ||
        cmd.watchdog_ms > kMaxWatchdogMs) {
      throw std::invalid_argument("CART_VEL_START watchdog_ms must be in [10, 500]");
    }
  } else if (verb == "CART_VEL") {
    cmd.action = CartVelAction::kUpdate;
    for (double& v : cmd.velocity) {
      if (!(input >> v) || !std::isfinite(v)) {
        throw std::invalid_argument("CART_VEL requires six finite velocity values");
      }
    }
  } else if (verb == "CART_VEL_STOP") {
    cmd.action = CartVelAction::kStop;
    if (!(input >> cmd.id) || !valid_cart_id(cmd.id)) {
      throw std::invalid_argument("Invalid CART_VEL_STOP command ID");
    }
  } else {
    throw std::invalid_argument("Unknown Cartesian velocity command: " + verb);
  }
  std::string extra;
  if (input >> extra) {
    throw std::invalid_argument("Unexpected trailing data in Cartesian velocity command");
  }
  return cmd;
}

// 1 kHz Cartesian velocity slew-rate limiter with watchdog and clean zero-ramp stop.
class CartesianVelController {
 public:
  struct StepResult {
    Twist velocity{};
    bool finished = false;
    bool watchdog_tripped = false;
  };

  CartesianVelController(double max_lin, double max_ang,
                         double watchdog_ms = kDefaultWatchdogMs) {
    if (!std::isfinite(max_lin) || max_lin <= 0.0 || max_lin > kHardMaxLinearVel) {
      throw std::invalid_argument("max_lin must be in (0, 0.25] m/s");
    }
    if (!std::isfinite(max_ang) || max_ang <= 0.0 || max_ang > kHardMaxAngularVel) {
      throw std::invalid_argument("max_ang must be in (0, 0.80] rad/s");
    }
    if (!std::isfinite(watchdog_ms) || watchdog_ms < kMinWatchdogMs ||
        watchdog_ms > kMaxWatchdogMs) {
      throw std::invalid_argument("watchdog_ms must be in [10, 500]");
    }
    max_lin_ = max_lin;
    max_ang_ = max_ang;
    watchdog_s_ = watchdog_ms / 1000.0;
  }

  void set_target(const Twist& raw) {
    const Twist clamped = clamp_twist(raw, max_lin_, max_ang_);
    if (stop_requested_) return;
    target_ = clamped;
    time_since_cmd_ = 0.0;
    watchdog_tripped_ = false;
  }

  void request_stop() noexcept {
    stop_requested_ = true;
    target_ = Twist{};
  }

  StepResult step(double dt_s) {
    if (!std::isfinite(dt_s) || dt_s < 0.0) {
      throw std::invalid_argument("dt_s must be finite and non-negative");
    }
    if (dt_s > 0.0) {
      time_since_cmd_ += dt_s;
      if (!stop_requested_ && time_since_cmd_ > watchdog_s_) {
        watchdog_tripped_ = true;
        target_ = Twist{};
      }
    }

    const bool halting = stop_requested_ || watchdog_tripped_;
    const Twist desired = halting ? Twist{} : target_;

    for (std::size_t i = 0; i < 6; ++i) {
      const double max_accel = i < 3 ? kMaxLinearAccel : kMaxAngularAccel;
      const double max_delta = max_accel * dt_s;
      const double diff = desired[i] - current_[i];
      if (std::abs(diff) <= max_delta) {
        current_[i] = desired[i];
      } else {
        current_[i] += std::copysign(max_delta, diff);
      }
      const double bound = i < 3 ? max_lin_ : max_ang_;
      current_[i] = std::clamp(current_[i], -bound, bound);
    }

    const bool at_zero = std::all_of(current_.begin(), current_.end(), [](double v) {
      return std::abs(v) <= kCartVelZeroEps;
    });
    if (at_zero && halting) {
      current_ = Twist{};
      return StepResult{current_, true, watchdog_tripped_};
    }
    return StepResult{current_, false, watchdog_tripped_};
  }

  const Twist& current() const noexcept { return current_; }
  const Twist& target() const noexcept { return target_; }
  double max_lin() const noexcept { return max_lin_; }
  double max_ang() const noexcept { return max_ang_; }
  double watchdog_s() const noexcept { return watchdog_s_; }
  bool stop_requested() const noexcept { return stop_requested_; }
  bool watchdog_tripped() const noexcept { return watchdog_tripped_; }

 private:
  double max_lin_ = 0.0;
  double max_ang_ = 0.0;
  double watchdog_s_ = kDefaultWatchdogMs / 1000.0;
  Twist current_{};
  Twist target_{};
  double time_since_cmd_ = 0.0;
  bool stop_requested_ = false;
  bool watchdog_tripped_ = false;
};

// Lock-free single-writer, single-reader seqlock for 1 kHz RT target updates.
class CartVelMailbox {
 public:
  CartVelMailbox() noexcept { reset(); }

  void reset() noexcept {
    seq_.store(0, std::memory_order_relaxed);
    for (auto& lane : slot_) {
      lane.store(0.0, std::memory_order_relaxed);
    }
  }

  void write(const Twist& value) noexcept {
    const std::uint64_t v = seq_.load(std::memory_order_relaxed);
    seq_.store(v + 1, std::memory_order_relaxed);  // odd: write in progress
    std::atomic_thread_fence(std::memory_order_release);
    for (std::size_t i = 0; i < 6; ++i) {
      slot_[i].store(value[i], std::memory_order_relaxed);
    }
    seq_.store(v + 2, std::memory_order_release);  // even: stable
  }

  bool try_read(std::uint64_t& last_seq, Twist& out) const noexcept {
    const std::uint64_t v1 = seq_.load(std::memory_order_acquire);
    if ((v1 & 1U) != 0U || v1 == last_seq) return false;
    Twist copy{};
    for (std::size_t i = 0; i < 6; ++i) {
      copy[i] = slot_[i].load(std::memory_order_relaxed);
    }
    std::atomic_thread_fence(std::memory_order_acquire);
    const std::uint64_t v2 = seq_.load(std::memory_order_relaxed);
    if (v1 != v2) return false;
    last_seq = v1;
    out = copy;
    return true;
  }

 private:
  std::atomic<std::uint64_t> seq_{0};
  std::array<std::atomic<double>, 6> slot_{};
};

}  // namespace fr3
