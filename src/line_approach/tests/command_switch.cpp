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
  {
    using namespace timing;
    CommandRouter r;
    const auto time = [](Ns t) { return Now{t * ms, (t + 5000) * ms}; };
    const auto cmd = [&](Ns t, Source source, Ns stamp, std::uint32_t id = 1, bool manual = false) {
      return r.handle(time(t), manual, at(0), source, stamp * ms, at(0.1), id);
    };
    check(cmd(1000, Source::planner, 1000).has_value(), "live planner");
    check(!cmd(1010, Source::planner, 1000) && !cmd(1020, Source::planner, 999),
          "duplicate and delayed planner do not refresh");
    check(cmd(1030, Source::approach, 1030).has_value(), "start session");
    check(!cmd(1040, Source::planner, 1040) && !cmd(1050, Source::approach, 1020),
          "no background commands or stale takeover");
    check(!r.handle(time(1130), false, at(0)) && r.source() == Source::none,
          "watchdog cannot publish the cached planner");
    check(!cmd(1131, Source::approach, 1131), "timed out session cannot return");
    check(!r.handle(time(1132), false, {}, Source::planner, 1132 * ms, at(0)),
          "cannot switch back without fresh pose");
    check(!r.handle(time(1133), false, at(0), Source::planner, 1133 * ms, at(2)),
          "cannot switch back to distant planner");
    auto first = cmd(1140, Source::planner, 1140);
    check(first && first->p == at(0).p, "first new planner starts at measured pose");
    check(cmd(1150, Source::approach, 1150, 2).has_value(), "explicit new start");
    check(!cmd(1250, Source::approach, 1250, 2) && r.source() == Source::none,
          "incoming callback cannot hide expiry before timer");
    check(cmd(1260, Source::approach, 1260, 3).has_value(), "next session");
    check(!cmd(1270, Source::planner, 1270, 0, true) && r.source() == Source::none,
          "manual priority on planner callback");
    check(!cmd(1280, Source::planner, 1280, 0, true), "manual still in charge");
    check(!cmd(1290, Source::approach, 1290, 3), "switch bounce cannot resume");
    check(cmd(1300, Source::approach, 1300, 4).has_value(), "new run after manual");
    r.reset_clock();
    check(!cmd(110, Source::approach, 110, 4) && !cmd(120, Source::planner, 1300),
          "clock rollback excludes old run and future packet");
    check(cmd(130, Source::approach, 130, 5).has_value(), "fresh run in new epoch");
    check(!cmd(140, Source::approach, 140, 4), "different session cannot preempt active one");
    check(!cmd(145, Source::approach, 145, 5, true), "manual on approach callback");
    check(!cmd(150, Source::approach, 150, 5), "no resume after direct takeover");
    auto invalid = at(0);
    invalid.yaw = std::numeric_limits<double>::quiet_NaN();
    check(!r.handle(time(160), false, at(0), Source::planner, 160 * ms, invalid), "NaN refused");
    check(!cmd(180, Source::planner, 80), "queued old command refused");
    check(!r.handle(time(190), false, at(0), Source::approach, 190 * ms, at(1), 6),
          "approach needs a nearby measured pose even after silence");
    check(!cmd(200, Source::approach, 200, 6), "refused session stays blocked");
  }
  {
    using namespace timing;
    CommandRouter r;
    const auto send = [&](Ns t, Source src, std::uint32_t id) {
      return r.handle({t, t}, false, at(0), src, t, at(0), id);
    };
    check(send(ms, Source::planner, 1).has_value(), "first tick planner");
    check(!send(ms, Source::approach, 8) && !send(11 * ms, Source::planner, 1) &&
          send(11 * ms, Source::approach, 8) && r.source() == Source::approach,
          "same-stamp planning cannot starve approach or publish twice");
    r.reset_clock();
    check(!send(ms, Source::approach, 7) && !send(ms, Source::approach, 0),
          "older and untagged sessions rejected");
  }
  {
    using namespace timing;
    CommandRouter r;
    check(r.handle({ms, ms}, false, at(0), Source::approach, ms, at(0), 4).has_value(),
          "begin handover check");
    check(r.handle({110 * ms, 110 * ms}, false, at(0), Source::planner, 110 * ms, at(0.4)) &&
          r.blending(), "planner blending after timeout");
    check(!r.handle({120 * ms, 120 * ms}, true, at(0)) && r.source() == Source::none &&
          !r.blending(), "manual switch cancels unfinished planner blend on a timer");
    check(!r.handle({130 * ms, 130 * ms}, true, at(0), Source::planner, 130 * ms, at(0.1)),
          "manual cannot resume an interrupted blend");
    check(!r.handle({140 * ms, 140 * ms}, false, at(0), Source::planner, 140 * ms, at(2)),
          "interrupted blend needs a nearby target again");
  }
  {
    auto moving = at(0);
    moving.yaw_rate = 0.4;
    check(!Handover(moving, at(0)).settled(), "yaw rate must also settle");
  }
  std::cout << (failures ? "FAILED" : "switch checks passed") << '\n';
  return failures != 0;
}
