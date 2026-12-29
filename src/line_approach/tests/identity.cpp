// Two parallel wires both inside the configured survey gates. The distractor
// sits closer to the platform and persists through a target-only dropout.
#include "line_approach/perception.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>

namespace la = line_approach;

int main() {
  std::mt19937 rng(914073);
  std::uniform_real_distribution<double> unit(-1, 1);
  std::normal_distribution<double> noise(0, .011);
  int visible = 0, good = 0, wrong = 0, absent = 0, false_lock = 0, missing_pair = 0;
  for (int trial = 0; trial < 24; ++trial) {
    const double yaw = la::pi * unit(rng);
    const la::Vec x(std::cos(yaw), std::sin(yaw), 0), left(-x.y(), x.x(), 0);
    const double sign = trial % 2 ? 1 : -1;
    const double gap = 3 + 2 * unit(rng);
    const double lateral = sign * (.36 + .06 * unit(rng));
    const la::Vec top(2, -3, 1);
    const la::Vec af = top + lateral * left + gap * la::Vec::UnitZ();
    const la::Vec other = top + (gap - .36) * la::Vec::UnitZ();
    la::Config cfg;
    cfg.enable_vision = false;
    cfg.prior_yaw = yaw + .1 * unit(rng);
    cfg.prior_world = af + (.09 * unit(rng)) * left + (.08 * unit(rng)) * la::Vec::UnitZ();
    la::Perception tracker(cfg);
    for (int i = 0; i < 110; ++i) {
      const bool present = i < 50 || i >= 60;
      la::Frame f;
      f.stamp = .1 * i;
      f.world_from_body.translation() = top - cfg.robot_top_body;
      const auto add_span = [&](const la::Vec& foot, double curvature) {
        for (int k = 0; k < 120; ++k) {
          const double start = .81 * (foot.z() - top.z() + .3);
          const double t = (k % 2 ? 1 : -1) * (start + (5.8 - start) * (unit(rng) + 1) / 2);
          f.points_world.push_back(foot + t * x + la::Vec(0, 0, curvature * t * t)
                                   + la::Vec(noise(rng), noise(rng), noise(rng)));
        }
      };
      if (present) add_span(af, .004);
      add_span(other, .007);
      for (int j = 0; j < 230; ++j)
        f.points_world.push_back(top + la::Vec(5 * unit(rng), 5 * unit(rng), 3 + 3 * unit(rng)));
      std::shuffle(f.points_world.begin(), f.points_world.end(), rng);
      const auto r = tracker.update(f);
      if (present) {
        ++visible;
        missing_pair += r.candidates < 2;
        if (r.status == la::Status::confirmed) {
          if ((r.foot_world - af).norm() < .10) ++good;
          else ++wrong;
        }
      } else {
        ++absent;
        false_lock += r.status == la::Status::confirmed || r.foot_world.allFinite();
      }
    }
  }
  std::cout << "visible=" << visible << " correct=" << good << " incorrect=" << wrong
            << " missing_pair=" << missing_pair << " target_absent=" << absent
            << " false_lock=" << false_lock << '\n';
  return good * 100 >= visible * 95 && !wrong && !false_lock && !missing_pair ? 0 : 1;
}
