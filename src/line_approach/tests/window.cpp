// Sparse Mid-360 sequences: how quickly a vanished target is dropped, and whether
// accumulation lags during a climb. A window must never keep a lost wire alive.
#include "line_approach/perception.hpp"
#include "scene.hpp"
#include <algorithm>
#include <cmath>
#include <future>
#include <iostream>
#include <vector>

using namespace line_approach;

namespace {
constexpr int seeds = 8, visible = 80;
struct Loss { bool locked = false; int ghosts = 0; double latency = 0; };
struct Climb { int frames = 0, confirmed = 0; double gap = 0, lateral = 0; };

Loss lose_target(int seed, double gap) {
  Loss out;
  Sensor sensor;
  sensor.mid360 = true;
  Perception tracker(survey(seed, false, sensor));
  bool dropped = false;
  for (int k = 0; k < visible + 60; ++k) {
    sensor.target = k < visible;
    const auto r = tracker.update(make_scene(seed, k, gap, false, sensor).frame);
    const bool confirmed = r.status == Status::confirmed;
    if (k < visible) out.locked = confirmed;
    else if (!confirmed) dropped = true;
    else if (dropped) ++out.ghosts;
    else out.latency = std::max(out.latency, 0.1 * (k - visible + 1));
  }
  return out;
}

Climb climb(int seed) {
  Climb out;
  Sensor sensor;
  sensor.mid360 = true;
  Perception tracker(survey(seed, false, sensor));
  for (int k = 0; k < 130; ++k) {
    const double gap = 3.0 - 0.03 * std::clamp(k - 50, 0, 66);  // 0.3 m/s from 3 m to 1 m
    const auto ex = make_scene(seed, k, gap, false, sensor);
    const auto r = tracker.update(ex.frame);
    const bool now = r.status == Status::confirmed;
    out.frames += now || out.frames;
    if (!now) continue;
    ++out.confirmed;
    out.gap = std::max(out.gap, std::abs(r.gap - ex.gap));
    out.lateral = std::max(out.lateral, std::abs(r.lateral - ex.lateral));
  }
  return out;
}
}  // namespace

int main() {
  bool ok = true;
  std::cout << "loss_gap_m,runs,locked_before_loss,max_latency_s,reacquired_ghosts\n";
  for (const double gap : {1.0, 1.5, 2.0, 3.0, 4.0}) {
    int locked = 0, ghosts = 0;
    double latency = 0;
    std::vector<std::future<Loss>> runs;
    for (int i = 0; i < seeds; ++i)
      runs.push_back(std::async(std::launch::async, lose_target, 21 + i, gap));
    for (auto& run : runs) {
      const Loss r = run.get();
      locked += r.locked;
      ghosts += r.ghosts;
      latency = std::max(latency, r.latency);
    }
    std::cout << gap << ',' << seeds << ',' << locked << ',' << latency << ',' << ghosts << '\n';
    // Below 2 m the hand-off document allows 0.3 s. Farther out returns are too sparse for
    // that, so only a bound on the measured limitation is enforced.
    ok &= locked == seeds && !ghosts && latency <= (gap <= 2 ? 0.3 : 1.0) + 1e-9;
  }

  std::cout << "climb_frames,confirmed_after_lock,max_abs_gap_m,max_abs_lateral_m\n";
  int frames = 0, confirmed = 0;
  double gap_error = 0, lateral_error = 0;
  std::vector<std::future<Climb>> runs;
  for (int i = 0; i < seeds; ++i) runs.push_back(std::async(std::launch::async, climb, 41 + i));
  for (auto& run : runs) {
    const Climb r = run.get();
    frames += r.frames;
    confirmed += r.confirmed;
    gap_error = std::max(gap_error, r.gap);
    lateral_error = std::max(lateral_error, r.lateral);
  }
  std::cout << frames << ',' << confirmed << ',' << gap_error << ',' << lateral_error << '\n';
  ok &= frames > 600 && confirmed * 100 >= 99 * frames && gap_error < 0.05 && lateral_error < 0.05;
  return ok ? 0 : 1;
}
