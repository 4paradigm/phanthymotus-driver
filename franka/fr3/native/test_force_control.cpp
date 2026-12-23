// Synthetic FCI samples, no robot or SDK. These check the handover detector,
// not the behavior of a real robot, payload, or person.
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
  void tick(double dt=.001) { c.step(dt, pose, wrench, j, q, dq); }
  void run(int n) {
    for (int i=0; i<n && !c.done && !c.fault; ++i) tick();
  }
};
}  // namespace

int main() {
  for (auto bad : {"2 0 1 10", "0 2 3 10", "0 0 0 10", "0 0 1 0", "0 0 1 61",
                   "0 0 1 nan", "1 0 3 10 extra", "1 0 3"}) {
    bool rejected = false;
    try { Rig invalid(bad); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "Malformed command admitted");
  }
  for (const auto mode : {"0", "1"}) {
    Pose tool{0,1,0,0, -1,0,0,0, 0,0,1,0, 0,0,0,1};
    Rig r(std::string(mode)+" 1 1 5", tool);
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
  Rig jerks("0 0 1 2");
  jerks.run(210);
  for (int i=0; i<200; ++i) {
    jerks.wrench[0] = i%2 ? -3.5 : -7;
    jerks.tick();
  }
  check(!jerks.c.done && !jerks.c.fault, "Unstable pull");
  Rig over("0 0 1 5");
  over.wrench = {15,20,0};
  over.tick();
  check(over.c.fault && over.c.feedback.peak == 25, "Vector force limit");
  Rig moment("0 0 1 5");
  moment.wrench[3] = 4;
  moment.tick();
  check(moment.c.fault, "External moment limit");
  Rig singular("0 0 1 5");
  singular.j[0] = .001;
  singular.tick();
  check(singular.c.fault, "Near singularity");
  Rig late("0 0 1 5");
  late.tick(.051);
  check(late.c.fault, "Missed deadline");
  Rig stale("0 0 1 5");
  stale.wrench[0] = std::numeric_limits<double>::quiet_NaN();
  stale.tick();
  check(stale.c.fault, "Invalid sample");
  Rig speed("0 0 1 5");
  speed.dq[0] = .1;
  speed.tick();
  check(speed.c.fault, "Speed limit");
  Rig drift("0 0 1 5");
  drift.pose[0] = .99;
  drift.tick();
  check(drift.c.fault, "Orientation drift");
  Rig disp("0 0 1 5");
  disp.run(210);
  disp.pose[12] = .004;
  disp.tick();
  check(disp.c.fault, "Displacement limit");
  Rig preload("0 0 1 5");
  preload.wrench[2] = 12.5;
  preload.tick();
  check(preload.c.fault, "Preloaded baseline limit");
  Rig timeout("0 0 -3 1");
  timeout.run(1010);
  check(timeout.c.fault && !timeout.c.done, "Timeout");

  // Handover give holding 250g (-2.45 N) and 600g (-5.88 N) objects.
  for (double weight_n : {2.45, 5.88}) {
    Rig g("0 0 1 5");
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
    Rig j6("0 0 1 5");
    j6.run(210);
    j6.wrench[0] = -4.5;
    j6.run(50);
    j6.tick(.006);
    check(!j6.c.fault && !j6.c.done, "6 ms jitter must not fault handover");
    j6.run(65);
    check(j6.c.done && !j6.c.fault, "6 ms jitter must preserve debounce");

    Rig j15("0 0 1 5");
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
  std::cout << "FR3 handover force checks passed\n";
}
