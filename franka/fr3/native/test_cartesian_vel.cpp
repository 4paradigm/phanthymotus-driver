// Hardware-free Cartesian velocity wire validation, slew limiter & watchdog tests.
// Runnable with:
// c++ -std=c++17 -pthread -Wall -Wextra -Wpedantic test_cartesian_vel.cpp -o /tmp/fr3-cart-vel-test
#include "cartesian_vel.h"

#include <atomic>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

template <typename Fn>
void rejects(Fn fn) {
  bool threw = false;
  try {
    fn();
  } catch (const std::exception&) {
    threw = true;
  }
  require(threw, "Expected invalid Cartesian velocity input to be rejected");
}
}  // namespace

int main() {
  // 1. Wire parsing: valid commands
  {
    require(fr3::is_cart_vel_line("CART_VEL_START cid_1 0.18 0.65 150"),
            "is_cart_vel_line should match CART_VEL_START");
    require(fr3::is_cart_vel_line("CART_VEL 0.05 -0.05 0 0 0.1 -0.2"),
            "is_cart_vel_line should match CART_VEL");
    require(fr3::is_cart_vel_line("CART_VEL_STOP cid_1"),
            "is_cart_vel_line should match CART_VEL_STOP");
    require(!fr3::is_cart_vel_line("MOVE cid_1 0.1 0.01 120 0 0 0 -1 0 1 0"),
            "is_cart_vel_line must ignore MOVE");

    const auto start = fr3::parse_cart_vel_command("CART_VEL_START cid_1 0.18 0.65 150");
    require(start.action == fr3::CartVelAction::kStart, "start action mismatch");
    require(start.id == "cid_1", "start id mismatch");
    require(std::abs(start.max_lin - 0.18) < 1e-12, "max_lin mismatch");
    require(std::abs(start.max_ang - 0.65) < 1e-12, "max_ang mismatch");
    require(std::abs(start.watchdog_ms - 150.0) < 1e-12, "watchdog_ms mismatch");

    const auto upd = fr3::parse_cart_vel_command("CART_VEL 0.1 -0.05 0.02 0.3 -0.2 0.1");
    require(upd.action == fr3::CartVelAction::kUpdate, "update action mismatch");
    require(std::abs(upd.velocity[0] - 0.1) < 1e-12, "vx mismatch");
    require(std::abs(upd.velocity[5] - 0.1) < 1e-12, "wz mismatch");

    const auto stop1 = fr3::parse_cart_vel_command("CART_VEL_STOP cid_1");
    require(stop1.action == fr3::CartVelAction::kStop && stop1.id == "cid_1",
            "CART_VEL_STOP mismatch");
  }

  // 2. Wire parsing: malformed, NaN/Inf, ceiling violations, trailing data
  for (const auto* line : {
           "",
           "CART_VEL_START bad/id 0.1 0.3 150",
           "CART_VEL_START id 0.26 0.3 150",     // exceeds 0.25 m/s hard ceiling
           "CART_VEL_START id 0.0 0.3 150",      // non-positive
           "CART_VEL_START id -0.1 0.3 150",     // negative
           "CART_VEL_START id 0.1 0.81 150",     // exceeds 0.80 rad/s hard ceiling
           "CART_VEL_START id 0.1 0.3 5",        // watchdog too small
           "CART_VEL_START id 0.1 0.3 600",      // watchdog too large
           "CART_VEL_START id nan 0.3 150",      // NaN
           "CART_VEL_START id 0.1 inf 150",      // Inf
           "CART_VEL_START id 0.1 0.3 150 extra",
           "CART_VEL 0.1 0 0 0 0",               // missing axis
           "CART_VEL 0.1 0 0 0 0 0 extra",       // trailing
           "CART_VEL nan 0 0 0 0 0",             // NaN
           "CART_VEL 0 inf 0 0 0 0",             // +Inf
           "CART_VEL 0 0 -inf 0 0 0",            // -Inf
           "CART_VEL_STOP bad/id",
           "CART_VEL_STOP id extra",
           "UNKNOWN id",
       }) {
    rejects([&] { fr3::parse_cart_vel_command(line); });
  }

  // 3. Clamping & non-finite rejection
  {
    const auto clamped = fr3::clamp_twist({1.0, -0.5, 0.05, 2.0, -2.0, 0.1}, 0.18, 0.65);
    require(std::abs(clamped[0] - 0.18) < 1e-12, "vx clamp failed");
    require(std::abs(clamped[1] + 0.18) < 1e-12, "vy clamp failed");
    require(std::abs(clamped[2] - 0.05) < 1e-12, "vz pass-through failed");
    require(std::abs(clamped[3] - 0.65) < 1e-12, "wx clamp failed");
    require(std::abs(clamped[4] + 0.65) < 1e-12, "wy clamp failed");
    require(std::abs(clamped[5] - 0.1) < 1e-12, "wz pass-through failed");

    rejects([&] {
      fr3::clamp_twist({std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 0}, 0.18, 0.65);
    });
    rejects([&] {
      fr3::clamp_twist({0, 0, 0, std::numeric_limits<double>::infinity(), 0, 0}, 0.18, 0.65);
    });
  }

  // 4. Slew-rate acceleration bounds at 1 kHz (0.8 m/s^2 linear, 2.5 rad/s^2 angular)
  {
    fr3::CartesianVelController ctrl(0.18, 0.65, 150.0);
    ctrl.set_target({0.5, -0.5, 0.0, 1.5, -1.5, 0.0});  // will clamp to +/-0.18, +/-0.65
    fr3::Twist prev{};
    constexpr double dt = 0.001;
    for (int i = 0; i < 400; ++i) {
      if (i % 50 == 0) {
        ctrl.set_target({0.5, -0.5, 0.0, 1.5, -1.5, 0.0});  // keep watchdog alive
      }
      const auto res = ctrl.step(dt);
      require(!res.finished, "Controller should not finish while fed");
      require(!res.watchdog_tripped, "Watchdog should not trip while fed");
      for (std::size_t j = 0; j < 3; ++j) {
        const double accel = std::abs(res.velocity[j] - prev[j]) / dt;
        require(accel <= fr3::kMaxLinearAccel + 1e-6, "Linear accel bound exceeded");
        require(std::abs(res.velocity[j]) <= 0.18 + 1e-12, "Linear velocity bound exceeded");
      }
      for (std::size_t j = 3; j < 6; ++j) {
        const double accel = std::abs(res.velocity[j] - prev[j]) / dt;
        require(accel <= fr3::kMaxAngularAccel + 1e-6, "Angular accel bound exceeded");
        require(std::abs(res.velocity[j]) <= 0.65 + 1e-12, "Angular velocity bound exceeded");
      }
      prev = res.velocity;
    }
    require(std::abs(ctrl.current()[0] - 0.18) < 1e-9, "Did not reach clamped vx");
    require(std::abs(ctrl.current()[3] - 0.65) < 1e-9, "Did not reach clamped wx");

    // 5. Watchdog at 150 ms ramps smoothly to zero and finishes cleanly
    ctrl.set_target({0.5, -0.5, 0.0, 1.5, -1.5, 0.0});  // reset watchdog timer to 0
    bool finished = false;
    int ticks_after_stop_feed = 0;
    for (int i = 0; i < 600; ++i) {
      const auto res = ctrl.step(dt);
      ++ticks_after_stop_feed;
      for (std::size_t j = 0; j < 3; ++j) {
        const double accel = std::abs(res.velocity[j] - prev[j]) / dt;
        require(accel <= fr3::kMaxLinearAccel + 1e-6, "Ramp-down linear accel exceeded");
      }
      for (std::size_t j = 3; j < 6; ++j) {
        const double accel = std::abs(res.velocity[j] - prev[j]) / dt;
        require(accel <= fr3::kMaxAngularAccel + 1e-6, "Ramp-down angular accel exceeded");
      }
      prev = res.velocity;
      if (res.finished) {
        finished = true;
        require(res.watchdog_tripped, "Expected watchdog_tripped on timeout finish");
        for (double v : res.velocity) {
          require(v == 0.0, "Final velocity must be exact zero");
        }
        break;
      }
    }
    require(finished, "Watchdog did not finish cleanly");
    // 150 ms watchdog + max(0.18/0.8=225ms, 0.65/2.5=260ms) = ~410 ms
    require(ticks_after_stop_feed >= 400 && ticks_after_stop_feed <= 425,
            "Unexpected watchdog + ramp-down duration");
  }

  // 6. Explicit CART_VEL_STOP ramps smoothly to zero and ignores subsequent targets
  {
    fr3::CartesianVelController ctrl(0.16, 0.50, 150.0);
    constexpr double dt = 0.001;
    for (int i = 0; i < 250; ++i) {
      if (i % 40 == 0) ctrl.set_target({0.16, 0, 0, 0, 0, 0.50});
      ctrl.step(dt);
    }
    ctrl.request_stop();
    ctrl.set_target({0.16, 0, 0, 0, 0, 0.50});  // must be ignored after stop
    fr3::Twist prev = ctrl.current();
    bool finished = false;
    for (int i = 0; i < 300; ++i) {
      const auto res = ctrl.step(dt);
      for (std::size_t j = 0; j < 3; ++j) {
        require(std::abs(res.velocity[j] - prev[j]) / dt <= fr3::kMaxLinearAccel + 1e-6,
                "Stop linear accel exceeded");
      }
      for (std::size_t j = 3; j < 6; ++j) {
        require(std::abs(res.velocity[j] - prev[j]) / dt <= fr3::kMaxAngularAccel + 1e-6,
                "Stop angular accel exceeded");
      }
      prev = res.velocity;
      if (res.finished) {
        finished = true;
        require(!res.watchdog_tripped, "Explicit stop should not flag watchdog");
        break;
      }
    }
    require(finished, "Explicit stop did not finish cleanly");
  }

  // 7. Lock-free mailbox roundtrip & 2-thread zero-tear stress test
  {
    fr3::CartVelMailbox box;
    std::uint64_t seq = 0;
    fr3::Twist out{};
    require(!box.try_read(seq, out), "Empty mailbox should not report data");
    box.write({0.05, -0.02, 0.01, 0.1, -0.1, 0.2});
    require(box.try_read(seq, out), "Mailbox should deliver written twist");
    require(std::abs(out[0] - 0.05) < 1e-12 && std::abs(out[5] - 0.2) < 1e-12,
            "Mailbox twist data mismatch");
    require(!box.try_read(seq, out), "Mailbox should not re-deliver unchanged twist");

    // 2-thread concurrency stress: every lane carries the same marker value so any
    // torn read across lanes is caught immediately.
    box.reset();
    std::atomic<bool> done{false};
    std::atomic<bool> torn{false};
    std::atomic<int> reads{0};
    std::thread reader([&] {
      std::uint64_t rseq = 0;
      fr3::Twist sample{};
      while (!done.load(std::memory_order_acquire)) {
        if (box.try_read(rseq, sample)) {
          reads.fetch_add(1, std::memory_order_relaxed);
          const double expected = sample[0];
          for (std::size_t i = 1; i < 6; ++i) {
            if (sample[i] != expected) {
              torn.store(true, std::memory_order_relaxed);
              return;
            }
          }
        }
      }
    });
    for (int i = 1; i <= 50000; ++i) {
      const double v = static_cast<double>(i) * 1e-6;
      box.write({v, v, v, v, v, v});
    }
    done.store(true, std::memory_order_release);
    reader.join();
    require(!torn.load(), "CartVelMailbox produced a torn twist across threads");
    require(reads.load() > 0, "CartVelMailbox stress reader observed zero samples");
  }

  std::cout << "FR3 Cartesian velocity validation, slew bounds and watchdog passed\n";
  return 0;
}
