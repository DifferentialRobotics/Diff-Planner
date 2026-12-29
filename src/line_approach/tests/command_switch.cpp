#include "line_approach/command_switch.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

using namespace line_approach;
using V3 = Eigen::Vector3d;

namespace {
int failures = 0;
void check(bool ok, const char* what) {
  if (!ok) { ++failures; std::cerr << "FAIL " << what << '\n'; }
}
Setpoint at(double x, double yaw = 0) {
  Setpoint s;
  s.p = V3(x, 0, 2);
  s.yaw = yaw;
  return s;
}
struct Bench {
  CommandSwitch sw;
  SwitchInput in;
  std::optional<Setpoint> out, last;
  double jump = 0, yaw_jump = 0;
  bool finite = true;
  ~Bench() { check(finite, "every setpoint is finite"); }
  Bench() { in.vehicle = at(0); }
  void step(int n = 1) {
    while (n--) {
      in.stamp += 0.01;
      out = sw.update(in);
      if (out && !(out->p.allFinite() && out->v.allFinite() && out->a.allFinite() &&
                   std::isfinite(out->yaw) && std::isfinite(out->yaw_rate))) finite = false;
      if (out && last) {
        jump = std::max(jump, (out->p - last->p).norm());
        yaw_jump = std::max(yaw_jump, std::abs(std::remainder(out->yaw - last->yaw, 2 * M_PI)));
      }
      last = out;
    }
  }
};
}  // namespace

int main() {
  {
    Bench b;
    b.step();
    check(!b.out && b.sw.source() == Source::none, "silent without a source");
    b.in.planner = at(20, 1);  // before any approach the planner is not judged
    b.step();
    check(b.out && b.out->p == b.in.planner->p && b.out->yaw == 1 && !b.sw.blending(), "planner passes unchanged");
    b.in.takeover = true;
    b.step();
    check(b.out.has_value(), "px4ctrl alone handles a takeover from the planner");
  }
  {
    Bench b;
    b.in.planner = at(0, 3.0);
    b.step(5);
    b.in.approach = at(0.3, -3.0);  // the short way round is through pi
    b.step(700);
    check(b.sw.source() == Source::approach && !b.sw.blending(), "approach wins and settles");
    check((b.out->p - b.in.approach->p).norm() < 2e-3, "approach reached");
    b.in.approach.reset();
    b.step(700);
    check(b.sw.source() == Source::planner && (b.out->p - b.in.planner->p).norm() < 2e-3, "near planner resumes");
    check(b.jump < 0.005 && b.yaw_jump < 0.01, "both handovers are continuous");
  }
  {
    Bench b;
    b.in.approach = at(0);
    b.step(5);
    b.in.approach.reset();
    b.step();
    check(!b.out && b.sw.source() == Source::none, "a dead approach is silenced at once");
    b.in.planner = at(3);
    b.step(100);
    check(!b.out, "far planner is refused after an approach");
    b.in.vehicle.reset();
    b.in.planner = at(0);
    b.step(5);
    check(!b.out, "no planner without odometry after an approach");
    b.in.vehicle = at(0.4, 1.5);
    b.step();
    check(b.out && b.sw.source() == Source::planner, "planner near the vehicle is accepted");
    check(b.out && (b.out->p - b.in.vehicle->p).norm() < 1e-3 && std::abs(b.out->yaw - 1.5) < 1e-3,
          "the planner resumes from the vehicle pose, not from its own heading");
    b.jump = b.yaw_jump = 0;
    b.step(1000);
    check(!b.sw.blending() && (b.out->p - b.in.planner->p).norm() < 2e-3 && std::abs(b.out->yaw) < 2e-3,
          "the resumed planner is reached");
    check(b.jump < 0.005 && b.yaw_jump < 0.01, "resuming after a pause is continuous");
  }
  {
    Bench b;
    b.in.approach = at(0);
    b.step(5);
    b.in.takeover = true;
    b.step();
    check(!b.out, "takeover silences in the same step");
    b.in.takeover = false;
    b.step(100);
    check(!b.out, "an interrupted approach cannot resume");
    b.in.approach.reset();
    b.step();
    b.in.approach = at(0);
    b.step();
    check(b.out && b.sw.source() == Source::approach, "a new approach may start");
  }
  {
    Bench b;
    b.in.planner = at(0);
    b.step(5);
    b.in.approach = at(0.6);
    b.step(50);
    check(b.sw.source() == Source::planner && b.jump < 1e-9, "a distant approach is refused, never blended");
    b.in.planner.reset();
    b.step(20);
    check(!b.out, "a refused approach does not start later");
  }
  std::cout << (failures ? "FAILED" : "switch checks passed") << '\n';
  return failures != 0;
}
