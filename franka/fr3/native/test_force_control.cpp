// Synthetic FCI samples, no robot or SDK. These check the controller, not
// the stability of a real robot, payload, or surface.
#include "force_control.h"
#include <iostream>
#include <limits>

namespace {
using namespace fr3;
void check(bool ok, const char* why) {
  if (!ok) throw std::runtime_error(why);
}

constexpr Pose identity{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
struct Rig {
  Pose pose = identity;
  Wrench wrench{};
  Jacobian j{};
  Joints q{0,-.5,0,-1.5,0,1.5,0}, dq{};
  ForceControl c;
  explicit Rig(const std::string& fields, Pose tool = identity)
      : c(parse_command("FORCE test " + fields).force, identity, tool) {
    for (int i=0; i<6; ++i) j[6*i+i] = i<3 ? .4 : 1;
  }
  Joints tick(double dt=.001) { return c.step(dt, pose, wrench, j, q, dq, {}); }
  void run(int n) {
    for (int i=0; i<n && !c.done && !c.fault; ++i) tick();
  }
};

const std::string press = "0 0 3 0 10 .5 .020 0 .004 15";
const std::string wipe = "1 0 3 1 10 0 .020 .012 .004 15";

void contact_test(bool wiping) {
  Rig r(wiping ? wipe : press);
  // Independent 2 kg point masses against a 5 kN/m elastic plane at +4 mm.
  int tracked = 0;
  double error_sum = 0;
  for (int i=0; i<15000 && !r.c.done; ++i) {
    r.wrench[2] = 5000*std::max(0., r.pose[14]-.004);
    auto tau = r.tick();
    if (r.c.fault) throw std::runtime_error(r.c.fault);
    if (std::string(r.c.feedback.phase) == "work") {
      ++tracked;
      error_sum += std::abs(r.wrench[2]-10);
    }
    for (int k=0; k<3; ++k) {
      r.dq[k] += .001*(tau[k]/.4 - r.wrench[k])/(2*.4);
      r.pose[12+k] += .001*.4*r.dq[k];
    }
  }
  check(r.c.done && tracked >= 499 && error_sum/tracked < 1, "Force tracking");
  check(std::abs(r.c.feedback.work_seconds - .001*tracked) < .002 &&
        r.c.feedback.work_error_integral/r.c.feedback.work_seconds < 1, "Work metrics");
  check(std::abs(r.pose[14]) < .001 && r.wrench[2] == 0, "Unload and retreat");
  check(std::abs(r.pose[12] - (wiping ? .012 : 0)) < .001, "Stroke distance");
  std::cout << (wiping ? "wipe" : "press") << " work_ticks=" << tracked
            << " MAE_N=" << error_sum/tracked << " peak_N=" << r.c.feedback.peak
            << " final_x_mm=" << r.pose[12]*1000 << '\n';
}
}  // namespace

int main() {
  for (auto bad : {"0 0 1 0 16 .5 .02 0 .005 10","1 0 1 -1 5 0 .01 .01 .005 10",
                   "0 0 1 0 nan .5 .02 0 .005 10","2 0 1 0 0 0 .01 0 0 10",
                   "1 0 3 2 5 0 .01 .06 .005 10","0 2 3 0 5 .5 .01 0 .005 10",
                   "3 0 3 0 0 0 0 0 0 10 extra", "3 0 0 0 0 0 0 0 0 10"}) {
    bool rejected = false;
    try { Rig invalid(bad); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Malformed command admitted");
  }
  contact_test(false);
  contact_test(true);
  for (const auto mode : {"2", "3"}) {
    Pose tool{0,1,0,0, -1,0,0,0, 0,0,1,0, 0,0,0,1};
    Rig r(std::string(mode)+" 1 1 0 0 0 0 0 0 5", tool);
    r.wrench[1] = .5;
    r.run(220);
    r.wrench[1] = 5;
    r.run(140);
    r.wrench[1] = -4;
    r.wrench[0] = 3;
    r.run(140);
    r.wrench[0] = 0;
    r.run(119);
    r.wrench[1] = .5;
    r.run(1);
    r.wrench[1] = -4;
    r.run(119);
    check(!r.c.done && !r.c.fault, "False or early trigger");
    r.run(1);
    check(r.c.done && r.c.feedback.normal == 4.5, "No stable handover trigger");
  }
  Rig jerks("2 0 1 0 0 0 0 0 0 2");
  jerks.run(210);
  for (int i=0; i<200; ++i) {
    jerks.wrench[0] = i%2 ? -3.5 : -7;
    jerks.tick();
  }
  check(!jerks.c.done && !jerks.c.fault, "Unstable pull");
  Rig over(press);
  over.wrench = {15,20,0};
  over.tick();
  check(over.c.fault && over.c.feedback.peak == 25, "Vector force limit");
  Rig lost(press);
  lost.run(250);
  lost.wrench[2] = 2;
  lost.tick();
  lost.wrench[2] = 0;
  lost.tick();
  check(lost.c.fault, "Lost contact");
  Rig singular(press);
  singular.j[0] = .001;
  singular.tick();
  check(singular.c.fault, "Near singularity");
  Rig late(press);
  late.tick(.010);
  check(late.c.fault, "Missed deadline");
  Rig stale(press);
  stale.wrench[0] = std::numeric_limits<double>::quiet_NaN();
  stale.tick();
  check(stale.c.fault, "Invalid sample");
  Rig speed(press);
  speed.dq[0] = .1;
  speed.tick();
  check(speed.c.fault, "Speed limit");
  Rig travel(press);
  travel.run(210);
  travel.pose[14] = .021;
  travel.tick();
  check(travel.c.fault, "Travel limit");
  Rig timeout("2 0 -3 0 0 0 0 0 0 1");
  timeout.run(1010);
  check(timeout.c.fault && !timeout.c.done, "Timeout");

  // Realistic Coulomb friction during wipe (mu = 0.25 -> 2.5 N tangential friction at 10 N).
  {
    Rig s(wipe);
    for (int i=0; i<15000 && !s.c.done && !s.c.fault; ++i) {
      double fn = 5000.0 * std::max(0.0, s.pose[14] - 0.004);
      double vx = 0.4 * s.dq[0];
      s.wrench[2] = fn;
      auto tau = s.tick();
      if (s.c.fault) break;
      double fx_cmd = tau[0] / 0.4;
      double fx_net = fx_cmd;
      if (fn > 0) {
        double mu_fn = 0.25 * fn;
        if (std::abs(vx) < 1e-5 && std::abs(fx_cmd) <= mu_fn) {
          fx_net = 0.0;
          s.wrench[0] = fx_cmd;
        } else {
          double sign = (std::abs(vx) >= 1e-5) ? (vx > 0 ? 1.0 : -1.0) : (fx_cmd > 0 ? 1.0 : -1.0);
          fx_net = fx_cmd - sign * mu_fn;
          s.wrench[0] = sign * mu_fn;
        }
      } else {
        s.wrench[0] = 0.0;
      }
      double fz_net = tau[2] / 0.4 - fn;
      s.dq[0] += 0.001 * fx_net / (2.0 * 0.4);
      s.dq[2] += 0.001 * fz_net / (2.0 * 0.4);
      s.pose[12] += 0.001 * 0.4 * s.dq[0];
      s.pose[14] += 0.001 * 0.4 * s.dq[2];
    }
    check(s.c.done && !s.c.fault, "Wipe with mu=0.25 Coulomb friction must complete");
    check(std::abs(s.c.feedback.stroke - 0.012) < 0.0015, "Wipe stroke under friction");
    std::cout << "wipe_mu0.25 stroke_mm=" << s.c.feedback.stroke*1000
              << " peak_N=" << s.c.feedback.peak << '\n';
  }

  // Press with 1.2 N static friction must complete including retreat.
  {
    Rig s(press);
    for (int i=0; i<15000 && !s.c.done && !s.c.fault; ++i) {
      double fn = 5000.0 * std::max(0.0, s.pose[14] - 0.004);
      s.wrench[2] = fn;
      auto tau = s.tick();
      if (s.c.fault) break;
      double vz = 0.4 * s.dq[2];
      double f_drive = tau[2] / 0.4 - fn;
      double f_fric = 1.2;
      double fz_net = (std::abs(vz) < 1e-5 && std::abs(f_drive) <= f_fric) ? 0.0
          : f_drive - ((std::abs(vz) >= 1e-5) ? (vz > 0 ? 1.0 : -1.0) : (f_drive > 0 ? 1.0 : -1.0)) * f_fric;
      s.dq[2] += 0.001 * fz_net / (2.0 * 0.4);
      s.pose[14] += 0.001 * 0.4 * s.dq[2];
    }
    check(s.c.done && !s.c.fault, "Press with 1.2 N friction must complete retreat");
    std::cout << "press_fric1.2 depth_mm=" << s.c.feedback.depth*1000
              << " peak_N=" << s.c.feedback.peak << '\n';
  }

  // Press with 1.5 N uncompensated gravity residual (inside <=2 N baseline limit).
  {
    Rig s(press);
    const double f_bias_z = 1.5;
    for (int i=0; i<15000 && !s.c.done && !s.c.fault; ++i) {
      double fn_surf = 5000.0 * std::max(0.0, s.pose[14] - 0.004);
      s.wrench[2] = fn_surf + f_bias_z;
      auto tau = s.tick();
      if (s.c.fault) break;
      double fz_net = tau[2] / 0.4 - fn_surf + f_bias_z;
      s.dq[2] += 0.001 * fz_net / (2.0 * 0.4);
      s.pose[14] += 0.001 * 0.4 * s.dq[2];
    }
    check(s.c.done && !s.c.fault, "Press with 1.5 N gravity residual must complete retreat");
    std::cout << "press_res1.5 depth_mm=" << s.c.feedback.depth*1000
              << " peak_N=" << s.c.feedback.peak << '\n';
  }

  // Air approach with 1.2 N friction must report "No contact within travel" instead of timeout.
  {
    Rig s("0 0 3 0 10 .5 .010 0 .004 15");
    for (int i=0; i<15000 && !s.c.done && !s.c.fault; ++i) {
      auto tau = s.tick();
      if (s.c.fault) break;
      double vz = 0.4 * s.dq[2];
      double f_drive = tau[2] / 0.4;
      double f_fric = 1.2;
      double fz_net = (std::abs(vz) < 1e-5 && std::abs(f_drive) <= f_fric) ? 0.0
          : f_drive - ((std::abs(vz) >= 1e-5) ? (vz > 0 ? 1.0 : -1.0) : (f_drive > 0 ? 1.0 : -1.0)) * f_fric;
      s.dq[2] += 0.001 * fz_net / (2.0 * 0.4);
      s.pose[14] += 0.001 * 0.4 * s.dq[2];
    }
    check(s.c.fault && std::string(s.c.fault) == "No contact within travel",
          "Air approach with friction must fail with no-contact");
  }

  // Handover give holding 250g (-2.45 N) and 600g (-5.88 N) objects.
  for (double weight_n : {2.45, 5.88}) {
    Rig g("2 0 1 0 0 0 0 0 0 5");
    g.wrench[2] = -weight_n;
    g.run(220);
    check(!g.c.fault && !g.c.done, "Weighted handover baseline must succeed");
    g.wrench[0] = -4.5;
    g.run(119);
    check(!g.c.done && !g.c.fault, "Weighted handover must debounce 120 ms");
    g.run(1);
    check(g.c.done && !g.c.fault, "Weighted handover must trigger after sustained pull");
  }

  // Handover read-loop jitter tolerance: 6 ms passes; 15 ms passes but resets 120 ms debounce.
  {
    Rig j6("2 0 1 0 0 0 0 0 0 5");
    j6.run(210);
    j6.wrench[0] = -4.5;
    j6.run(50);
    j6.tick(.006);
    check(!j6.c.fault && !j6.c.done, "6 ms jitter must not fault handover");
    j6.run(65);
    check(j6.c.done && !j6.c.fault, "6 ms jitter must preserve debounce");

    Rig j15("2 0 1 0 0 0 0 0 0 5");
    j15.run(210);
    j15.wrench[0] = -4.5;
    j15.run(100);
    j15.tick(.015);
    check(!j15.c.fault && !j15.c.done, "15 ms jitter must not fault handover");
    j15.run(119);
    check(!j15.c.done && !j15.c.fault, "15 ms jitter must reset 120 ms debounce");
    j15.run(1);
    check(j15.c.done && !j15.c.fault, "Post-jitter sustained pull must trigger");
  }

  // 7-DOF nullspace posture holding resists drift on redundant joint (index 6).
  {
    Rig ns(press);
    ns.tick();  // latch q_start
    ns.q[6] += 0.2;
    auto tau = ns.tick();
    check(!ns.c.fault && tau[6] < -0.5, "Nullspace must pull redundant joint back toward q_start");
    auto nst = nullspace_torque(ns.j, ns.q, Joints{0,-.5,0,-1.5,0,1.5,0}, Joints{});
    check(nst[6] < -0.5 && std::abs(nst[0]) < 1e-6, "Nullspace torque must act in J nullspace");
  }

  // damping_stop produces bounded dissipative torque and handles NaN safely.
  {
    Rig ds(press);
    Joints dq{1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 10.0};
    Joints cor{0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    auto tau = ds.c.damping_stop(dq, cor);
    check(std::abs(tau[0] - (-1.5)) < 1e-9 && std::abs(tau[1] - 2.0) < 1e-9 && tau[6] == -8.0,
          "damping_stop must clamp and damp");
    dq[2] = std::numeric_limits<double>::quiet_NaN();
    check(ds.c.damping_stop(dq, cor)[2] == 0.0, "damping_stop must zero non-finite entry");
  }
  std::cout << "FR3 force checks passed\n";
}
