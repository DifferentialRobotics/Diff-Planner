#include "line_approach/approach.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

using namespace line_approach;
using V3 = Eigen::Vector3d;

namespace {
int failures = 0;
void check(bool ok, const char* what) {
  if (!ok) { ++failures; std::cerr << "FAIL " << what << '\n'; }
}
ApproachConfig config() {
  ApproachConfig c;
  c.fence_point = V3(0, -1.5, 0);
  c.fence_normal = V3(0, 1, 0);
  return c;
}
template <class F> bool throws(F f) {
  try { f(); } catch (const std::invalid_argument&) { return true; }
  return false;
}
// Wire along +X (east), so the field side is +Y (north) and up is +Z: the ENU convention.
struct Bench {
  Approach control{config()};
  ApproachInput in;
  ApproachOutput out;
  V3 wire{0, 0.3, 5};
  Bench() {
    in.odometry_ok = true;
    in.vehicle.p = in.reference.p = V3(0, 0, 1.7);
  }
  void step(bool see = true) {
    in.stamp += 0.01;
    in.start = true;
    in.sighting.reset();
    if (see) {
      Sighting s;
      s.stamp = in.stamp;
      s.confirmed = true;
      s.foot = wire;
      s.foot.x() = in.vehicle.p.x();
      in.sighting = s;
    }
    out = control.update(in);
    if (out.active) in.vehicle.p = out.setpoint.p, in.vehicle.v = out.setpoint.v;
  }
  void until(Phase phase) { for (int i = 0; i < 20000 && out.phase != phase; ++i) step(); }
};
}  // namespace

int main() {
  check(throws([] { Approach a{ApproachConfig()}; }), "a fence is mandatory");
  check(throws([] { auto c = config(); c.target_gap = 0.65; Approach a(c); }), "target too close to minimum");
  check(throws([] { auto c = config(); c.max_climb = std::nan(""); Approach a(c); }), "NaN limit");

  {
    Bench b;
    b.until(Phase::align);
    check(b.out.lateral > 0.25, "a wire to the north is a positive lateral offset");
    b.until(Phase::hover);
    check((b.out.setpoint.p - V3(0, 0.3, 3.7)).norm() < 0.05, "ENU hover point below the wire");
    // A wire that sinks slowly onto the vehicle must never see a command inside min_gap.
    bool safe = true, retreated = false;
    for (int i = 0; i < 6000; ++i) {
      if (b.out.phase == Phase::hover) b.wire.z() -= 0.004;
      b.in.vehicle.p = V3(0, 0.3, 3.7);  // vehicle does not follow
      b.step();
      if (b.out.phase == Phase::hover) safe &= b.wire.z() - b.out.setpoint.p.z() - 0.3 >= 0.6;
      retreated |= b.out.phase == Phase::retreat;
    }
    check(safe && retreated, "sinking wire");
  }
  {
    Bench b;
    b.until(Phase::ascend);
    b.in.takeover = true;
    b.step();
    check(!b.out.active && b.out.phase == Phase::idle && b.out.reason == Reason::takeover, "takeover stops at once");
    b.in.takeover = false;
    for (int i = 0; i < 100; ++i) b.step();
    check(!b.out.active, "start held high does not restart after a takeover");
  }
  {
    Bench b;
    b.until(Phase::ascend);
    b.in.takeover = true;
    b.in.stamp -= 25;  // the clock was set back
    check(!b.control.update(b.in).active, "takeover works while the clock stands still");
  }
  {
    Bench b;
    b.in.takeover = true;
    b.step();
    check(!b.out.active, "no start while the pilot has the vehicle");
  }
  {
    Bench b;
    b.in.reference.p.x() += 0.8;
    b.step();
    check(!b.out.active && b.out.reason == Reason::refused, "reference far from the vehicle");
  }
  {
    Bench b;
    b.in.reference.p.y() = b.in.vehicle.p.y() = -2;
    b.step();
    check(!b.out.active && b.out.reason == Reason::refused, "start outside the fence");
  }
  {
    Bench b;
    b.until(Phase::hover);
    b.in.vehicle.p.x() = std::nan("");
    b.step();
    check(!b.out.active && b.out.reason == Reason::odometry, "NaN odometry");
  }
  {
    // Random sightings, including garbage, must never break the command limits.
    std::mt19937 rng(5);
    std::uniform_real_distribution<double> u(-1, 1);
    bool finite = true, smooth = true;
    for (int run = 0; run < 200; ++run) {
      Bench b;
      Setpoint prev = b.in.reference;
      for (int i = 0; i < 3000; ++i) {
        b.wire = V3(0, 0.3 + 0.2 * u(rng), 5 + 0.2 * u(rng));
        if (u(rng) > 0.9) b.wire.z() = std::nan("");
        b.step(u(rng) > -0.8);
        if (!b.out.active) break;
        const auto& s = b.out.setpoint;
        finite &= s.p.allFinite() && s.v.allFinite() && std::isfinite(s.yaw);
        if (!b.out.limited)
          smooth &= (s.v - prev.v).norm() <= 0.3 * 0.01 + 1e-9 && (s.p - prev.p - s.v * 0.01).norm() < 1e-9;
        prev = s;
      }
    }
    check(finite, "finite commands");
    check(smooth, "bounded acceleration under random sightings");
  }
  {
    Setpoint from, to;
    from.p = V3(1, 2, 3); from.v = V3(0.1, 0, -0.1); from.yaw = 3.1;
    to.p = V3(1.2, 1.9, 3.1); to.yaw = -3.1;
    Handover h(from, to);
    Setpoint prev = from;
    bool smooth = true;
    int n = 0;
    for (; n < 3000 && !h.settled(); ++n) {
      const auto s = h.step(to, 0.01);
      smooth &= (s.p - prev.p).norm() < 0.0035 && (s.v - prev.v).norm() < 0.0031 &&
                std::abs(std::remainder(s.yaw - prev.yaw, 2 * M_PI)) < 0.0035;
      prev = s;
    }
    check(smooth && h.settled() && (prev.p - to.p).norm() < 2e-3, "handover is continuous and settles");
  }
  std::cout << (failures ? "FAILED" : "approach checks passed") << '\n';
  return failures != 0;
}
