// Hardware-free trajectory and wire validation. Also runnable with:
// c++ -std=c++17 -Wall -Wextra -Wpedantic test_joint_motion.cpp -o /tmp/fr3-motion-test
#include "joint_motion.h"

#include <iostream>
#include <limits>
#include <thread>

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
template <typename Function>
void rejects(Function function) {
  bool rejected = false;
  try { function(); } catch (const std::exception&) { rejected = true; }
  require(rejected, "Expected malformed/unsafe command to be rejected");
}
}  // namespace

int main() {
  const auto command = fr3::parse_command("MOVE abc_1 0.08726646259971647 0.008726646259971648 120 0 -0.5 0 -1.5 0 1.5 0");
  require(command.id == "abc_1", "Command identity not preserved");
  require(fr3::parse_command("STOP abc_1").action == "STOP", "STOP not parsed");
  require(fr3::parse_command("QUIT").action == "QUIT", "QUIT not parsed");
  for (const auto* line : {
       "MOVE a 0.1 0.01 120 0 0 0 -1 0 1",  // missing joint
       "MOVE a 0.1 0.01 120 0 0 0 -1 0 1 nan",
       "MOVE a 1 0.01 120 0 0 0 -1 0 1 0",  // excessive speed
       "MOVE a 0.1 0.01 120 0 0 0 0 0 1 0", // J4 limit
       "MOVE a 0.1 0.01 120 0 0 0 -1 0 0 0",// J6 limit
       "MOVE a 0.1 0.01 0 0 0 0 -1 0 1 0",  // deadline
       "MOVE a 0.1 0.1 120 0 0 0 -1 0 1 0", // tolerance
       "STOP bad/id", "STOP id extra", "QUIT extra", "RECOVER id"}) {
    rejects([&] { fr3::parse_command(line); });
  }
  auto start = command.target;
  start[0] = -0.4;
  start[2] = 0.2;
  start[5] = 1.0;
  const fr3::Trajectory trajectory(start, command);
  require(fr3::max_error(trajectory.at(0), start) == 0, "Trajectory start is discontinuous");
  require(fr3::max_error(trajectory.at(trajectory.duration()), command.target) < 1e-12,
          "Trajectory does not reach its target");
  auto previous = start;
  const double step = trajectory.duration() / 20000.0;
  auto previous_velocity = fr3::Joints{};
  auto previous_acceleration = fr3::Joints{};
  for (int sample = 1; sample <= 20000; ++sample) {
    const auto current = trajectory.at(sample * step);
    fr3::validate_joints(current);
    for (std::size_t joint = 0; joint < 7; ++joint) {
      const double velocity = (current[joint] - previous[joint]) / step;
      const double acceleration = (velocity - previous_velocity[joint]) / step;
      const double jerk = (acceleration - previous_acceleration[joint]) / step;
      require(std::abs(velocity) <= command.speed + 1e-6, "Velocity bound exceeded");
      require(std::abs(acceleration) <= 0.30001, "Acceleration bound exceeded");
      require(std::abs(jerk) <= 1.001, "Jerk bound exceeded");
      const double direction = command.target[joint] - start[joint];
      require(direction * velocity >= -1e-10, "Trajectory is not monotonic");
      previous_velocity[joint] = velocity;
      previous_acceleration[joint] = acceleration;
    }
    previous = current;
  }
  auto invalid = command;
  invalid.timeout = 1;
  rejects([&] { fr3::Trajectory too_long(start, invalid); });
  invalid.target[0] = std::numeric_limits<double>::infinity();
  rejects([&] { fr3::validate_joints(invalid.target); });
  invalid.target = command.target;
  invalid.target[0] = fr3::kUpper[0];
  rejects([&] { fr3::validate_joints(invalid.target); });
  require(fr3::max_error(start, command.target) == 0.5, "Measured completion error is wrong");
  auto continuous = command;
  continuous.path = {start, start, command.target, command.target};
  continuous.timeout = 600;
  const fr3::PathTrajectory smooth(start, continuous);
  require(fr3::max_error(smooth.at(0), start) < 1e-12, "PATH start jumped");
  require(fr3::max_error(smooth.at(smooth.duration()), command.target) < 1e-12, "PATH end missed");
  const double dt = smooth.duration()/50000;
  previous = smooth.at(0);
  previous_velocity = {};
  previous_acceleration = {};
  for (int n=1; n<=50000; ++n) {
    const auto q = smooth.at(n*dt);
    fr3::validate_joints(q);
    for (std::size_t j=0;j<7;++j) {
      const double v = (q[j]-previous[j])/dt;
      const double a = (v-previous_velocity[j])/dt;
      const double jerk = (a-previous_acceleration[j])/dt;
      require(std::abs(v) <= continuous.speed+1e-6, "PATH velocity exceeded");
      require(std::abs(a) <= .15001, "PATH acceleration exceeded");
      require(std::abs(jerk) <= .501, "PATH jerk exceeded");
      previous_velocity[j]=v;
      previous_acceleration[j]=a;
    }
    previous=q;
  }
  auto faster = continuous;
  faster.speed = .4;
  const auto positive = [](const fr3::Joints&) {
    fr3::Joints limits;
    limits.fill(.01);
    return limits;
  };
  const auto negative = [](const fr3::Joints&) {
    fr3::Joints limits;
    limits.fill(-.01);
    return limits;
  };
  const fr3::PathTrajectory unrestricted(start, faster);
  const fr3::PathTrajectory limited(start, faster, positive, negative);
  require(limited.duration() > unrestricted.duration(), "Directional limits must slow PATH");
  faster.timeout = unrestricted.duration()+2.1;
  rejects([&] { fr3::PathTrajectory bad(start, faster, positive, negative); });
  auto wrong_start=start;
  wrong_start[0]+=.01;
  rejects([&] { fr3::PathTrajectory bad(wrong_start, continuous); });
  {
    const fr3::Joints start{0, 0, 0, -1, 0, 1, 0};
    auto goal = start;
    goal[6] += .02;
    std::ostringstream wire;
    wire << "TIMED t .1 .001 10 1 4";
    for (const auto& point : {start, start, start, goal, goal, goal})
      for (double q : point) wire << ' ' << q;
    const auto command = fr3::parse_command(wire.str());
    const fr3::TimedTrajectory timed(start, command);
    require(fr3::max_error(timed.at(0), start) < 1e-12, "TIMED start jumped");
    require(fr3::max_error(timed.at(timed.duration()), goal) < 1e-12, "TIMED end missed");
    require(std::abs(timed.at(3.)[6] - .01) < 1e-12, "TIMED midpoint incorrect");
    auto faster_timed = command;
    faster_timed.speed = .5;
    faster_timed.timed.front().end = .25;
    const fr3::TimedTrajectory faster_motion(start, faster_timed);
    require(faster_motion.duration() < timed.duration(), "FR3 limits should allow a faster TIMED path");
    auto high_acceleration = faster_timed;
    high_acceleration.speed = 1.;
    high_acceleration.timed.front().end = .15;
    rejects([&] { fr3::TimedTrajectory invalid(start, high_acceleration); });
    // The requested speed is unbounded by the parser; the physical limit is not.
    const fr3::VelocityLimits upper = [](const fr3::Joints&) {
      fr3::Joints limit; limit.fill(.06); return limit; };
    const fr3::VelocityLimits lower = [](const fr3::Joints&) {
      fr3::Joints limit; limit.fill(-.06); return limit; };
    const fr3::TimedTrajectory within_limits(start, command, upper, lower);
    require(within_limits.duration() == timed.duration(), "Velocity limits changed a legal TIMED path");
    rejects([&] { fr3::TimedTrajectory invalid(start, faster_timed, upper, lower); });
    const fr3::VelocityLimits no_allowance = [](const fr3::Joints&) {
      fr3::Joints limit; limit.fill(std::numeric_limits<double>::quiet_NaN()); return limit; };
    rejects([&] { fr3::TimedTrajectory invalid(start, command, no_allowance, lower); });
    auto high_jerk = command;
    high_jerk.timed.front().end = .002;
    for (size_t i = 3; i < 6; ++i) high_jerk.timed.front().controls[i][6] = .0000005;
    rejects([&] { fr3::TimedTrajectory invalid(start, high_jerk); });
    auto discontinuous = command;
    discontinuous.timed.front().controls[1][6] += .01;
    rejects([&] { fr3::TimedTrajectory invalid(start, discontinuous); });
    auto short_segment = command;
    short_segment.timed.front().end = .01;
    rejects([&] { fr3::TimedTrajectory invalid(start, short_segment); });
  }

  require(fr3::parse_command("PATH p .02 .001 600 2 0 0 0 -1 0 1 0 .1 0 0 -1 0 1 0").path.size()==2,
          "PATH wire format failed");
  rejects([&] { fr3::parse_command("PATH p .02 .001 600 22"); });
  rejects([&] { fr3::parse_command("PATH p .02 .001 600 2 0"); });

  // SERVO_START / SERVO_TARGET parsing and ServoTracker C2 smoothness checks.
  {
    const auto start_cmd = fr3::parse_command("SERVO_START s1 0.17453292519943295 0.25");
    require(start_cmd.action == "SERVO_START" && start_cmd.id == "s1", "SERVO_START parse failed");
    require(std::abs(start_cmd.speed - fr3::kMaxSpeed) < 1e-12 &&
                std::abs(start_cmd.watchdog - 0.25) < 1e-12,
            "SERVO_START parameters mismatch");
    rejects([&] { fr3::parse_command("SERVO_START s1 0.5 0.25"); });
    rejects([&] { fr3::parse_command("SERVO_START s1 0.17 0.01"); });
    const auto target_cmd = fr3::parse_command("SERVO_TARGET s1 0.1 -0.2 0.0 -1.5 0.0 1.5 0.0");
    require(target_cmd.action == "SERVO_TARGET" && target_cmd.id == "s1", "SERVO_TARGET parse failed");
    rejects([&] { fr3::parse_command("SERVO_TARGET s1 0.0 0.0 0.0 0.5 0.0 1.5 0.0"); });

    const fr3::Joints init{0.0, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0};
    const fr3::Joints goal{0.2, -0.2, 0.0, -1.5, 0.0, 1.5, 0.0};
    fr3::ServoTracker tracker(init, fr3::kMaxSpeed);
    fr3::Joints prev = init;
    for (int step = 0; step < 2000; ++step) {
      const auto q = tracker.step(goal, 0.001);
      for (std::size_t j = 0; j < 7; ++j) {
        require(std::abs(q[j] - prev[j]) / 0.001 <= fr3::kMaxSpeed + 1e-9,
                "ServoTracker exceeded max_speed");
        require(q[j] >= fr3::kLower[j] + fr3::kLimitMargin - 1e-12 &&
                    q[j] <= fr3::kUpper[j] - fr3::kLimitMargin + 1e-12,
                "ServoTracker exceeded joint limits");
      }
      prev = q;
    }
    require(std::abs(tracker.position()[0] - goal[0]) < 0.01, "ServoTracker did not converge to goal");
    for (int step = 0; step < 1000; ++step) tracker.hold(0.001);
    require(tracker.is_stationary(), "ServoTracker did not decelerate to stationary on hold");

    // Hold from active nonzero velocity and acceleration (both positive and negative
    // directions): verify zero reverse overshoot past stop point and strict jerk continuity.
    const fr3::Joints active_goal{0.8, -0.8, 0.5, -1.5, 0.0, 1.5, 0.0};
    fr3::ServoTracker braking_tracker(init, fr3::kMaxSpeed);
    fr3::Joints prev_q = init;
    fr3::Joints prev_v{};
    fr3::Joints prev_a{};
    constexpr double kDt = 0.001;
    // Accelerate for 120 ms so joint 0/2 have positive v,a and joint 1 has negative v,a.
    for (int step = 0; step < 120; ++step) {
      const auto q = braking_tracker.step(active_goal, kDt);
      for (std::size_t j = 0; j < 7; ++j) {
        const double v = (q[j] - prev_q[j]) / kDt;
        const double a = (v - prev_v[j]) / kDt;
        prev_v[j] = v;
        prev_a[j] = a;
      }
      prev_q = q;
    }
    const double moving_speed = 0.4 * fr3::kMaxSpeed;
    require(prev_v[0] > moving_speed && prev_v[1] < -moving_speed &&
                prev_a[0] > 0.0 && prev_a[1] < 0.0,
            "ServoTracker was not accelerating in both directions before hold() test");
    for (int step = 0; step < 1000; ++step) {
      const auto q = braking_tracker.hold(kDt);
      // Joint 0/2 were moving positively: must never reverse downward.
      require(q[0] >= prev_q[0] - 1e-12, "ServoTracker::hold() overshot and reversed on +v joint");
      require(q[2] >= prev_q[2] - 1e-12, "ServoTracker::hold() overshot and reversed on +v joint");
      // Joint 1 was moving negatively: must never reverse upward.
      require(q[1] <= prev_q[1] + 1e-12, "ServoTracker::hold() overshot and reversed on -v joint");
      for (std::size_t j = 0; j < 7; ++j) {
        const double v = (q[j] - prev_q[j]) / kDt;
        const double a = (v - prev_v[j]) / kDt;
        const double jerk = std::abs(a - prev_a[j]) / kDt;
        require(jerk <= 40.5, "ServoTracker::hold() exceeded jerk limit");
        prev_v[j] = v;
        prev_a[j] = a;
      }
      prev_q = q;
    }
    require(braking_tracker.is_stationary(),
            "ServoTracker::hold() did not come to rest from active motion");

    // Single-writer ServoSlot startup sequence handoff: stale targets written before
    // SERVO_START are ignored, and a target arriving before control() begins is preserved.
    fr3::ServoSlot slot;
    const auto t0 = fr3::ServoSlot::Clock::now();
    slot.store(init, t0);
    const auto start_seq = slot.sequence();
    fr3::Joints loaded{};
    fr3::ServoSlot::Clock::time_point loaded_time{};
    std::uint64_t loaded_seq = 0;
    require(slot.load(loaded, loaded_time, loaded_seq) && loaded_seq == start_seq,
            "ServoSlot should not report stale pre-start target as newer than start_seq");
    const auto t1 = t0 + std::chrono::milliseconds(5);
    slot.store(goal, t1);
    require(slot.load(loaded, loaded_time, loaded_seq) && loaded_seq > start_seq,
            "ServoSlot lost target written after SERVO_START acceptance");
    require(fr3::max_error(loaded, goal) < 1e-12 && loaded_time == t1,
            "ServoSlot returned corrupted target or timestamp");

    // Concurrent single-producer / single-consumer stress test: verify zero torn
    // joint vectors, monotonic sequence numbers, and exact final snapshot.
    fr3::ServoSlot concurrent_slot;
    std::atomic<bool> producer_done{false};
    constexpr int kIterations = 50000;
    std::thread producer([&] {
      for (int i = 1; i <= kIterations; ++i) {
        const double base = 0.00001 * static_cast<double>(i);
        fr3::Joints sample{
            base,
            -0.2 + base,
            2.0 * base,
            -1.5 + base,
            -base,
            1.5 + base,
            0.5 * base,
        };
        concurrent_slot.store(sample, t0 + std::chrono::microseconds(i));
      }
      producer_done.store(true, std::memory_order_release);
    });

    std::uint64_t last_seen_seq = 0;
    while (!producer_done.load(std::memory_order_acquire)) {
      fr3::Joints s{};
      fr3::ServoSlot::Clock::time_point ts{};
      std::uint64_t seq = 0;
      if (concurrent_slot.load(s, ts, seq)) {
        require(seq >= last_seen_seq, "ServoSlot sequence regressed under concurrency");
        last_seen_seq = seq;
        const double b = s[0];
        require(std::abs(s[1] - (-0.2 + b)) < 1e-12 &&
                    std::abs(s[2] - (2.0 * b)) < 1e-12 &&
                    std::abs(s[3] - (-1.5 + b)) < 1e-12 &&
                    std::abs(s[4] - (-b)) < 1e-12 &&
                    std::abs(s[5] - (1.5 + b)) < 1e-12 &&
                    std::abs(s[6] - (0.5 * b)) < 1e-12,
                "ServoSlot observed a torn 7-joint vector under concurrency");
        const auto expected_us = static_cast<std::int64_t>(seq);
        const auto actual_us =
            std::chrono::duration_cast<std::chrono::microseconds>(ts - t0).count();
        require(actual_us == expected_us, "ServoSlot timestamp did not match sequence");
      }
    }
    producer.join();

    fr3::Joints final_q{};
    fr3::ServoSlot::Clock::time_point final_ts{};
    std::uint64_t final_seq = 0;
    require(concurrent_slot.load(final_q, final_ts, final_seq) &&
                final_seq == static_cast<std::uint64_t>(kIterations),
            "ServoSlot did not deliver final target after producer finished");
    require(std::abs(final_q[0] - 0.5) < 1e-12, "ServoSlot final joint target mismatch");
  }
  std::cout << "FR3 command validation and trajectory bounds passed\n";
}
