// Raw candidate stress diagnostics, independent of survey selection and tracking.
#include "line_approach/types.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <random>

namespace la = line_approach;

int main() {
  const char* scenarios[] = {"stacked", "stacked_5m", "one_sided", "absent", "dense_noise"};
  std::mt19937 rng(8635);
  const auto u = [&] { return std::uniform_real_distribution<double>(-1, 1)(rng); };
  std::normal_distribution<double> noise(0, 0.012);
  constexpr int frames = 150;
  bool healthy = true;
  std::cout << "case,frames,expected_lines,target_hits,target_abs_dz_gt_5cm,"
               "missing_lines,unmatched_candidates,bad_frames,max_target_abs_dz_m,"
               "max_target_abs_dy_m,max_target_abs_yaw_rad\n";
  for (int test = 0; test < 5; ++test) {
    const bool positive = test != 2 && test != 3;
    double max_z = 0, max_y = 0, max_yaw = 0;
    int hits = 0, large_z = 0, missing = 0, unmatched = 0, bad = 0;
    for (int frame = 0; frame < frames; ++frame) {
      la::Config cfg;
      const double yaw = u() * 2.9;
      cfg.prior_yaw = yaw + u() * 0.18;
      const la::Vec top(5, 6, 2), axis(std::cos(yaw), std::sin(yaw), 0);
      const la::Vec left(-axis.y(), axis.x(), 0);
      const double h = test == 1 ? 5.0 : 3 + u() * 2;
      const double b = u() * 0.6;
      const double lateral[] = {b, b, b + 1.2};
      const double height[] = {h, h + 0.5, h - 0.3};
      la::Cloud cloud;
      const auto wire = [&](double y, double z) {
        const double q = 0.006 + u() * 0.005;
        const double first = 0.8 * z + 0.25;
        for (int j = 0; j < 50; ++j) {
          double x = first + (u() + 1) / 2 * (5.8 - first);
          if (test != 2 && j % 2 == 0) x = -x;
          const double dz = noise(rng), dy = noise(rng), dx = noise(rng);
          cloud.push_back(top + axis * (x + dx) + left * (y + dy) +
                          la::Vec::UnitZ() * (z + q * x * x + dz));
        }
      };
      if (test != 3) wire(b, h);
      if (positive) {
        wire(b, h + 0.5);
        wire(b + 1.2, h - 0.3);
      }
      // Pole, transverse arm and independent background points inside the ROI.
      for (int j = 0; j < 150; ++j) {
        const double pole_z = u() * 3.5 + 3.5, pole_x = 2.3 + noise(rng);
        cloud.push_back(top + axis * pole_x + left * 0.8 + la::Vec::UnitZ() * pole_z);
        const double arm_z = h + noise(rng), arm_y = 0.8 + u() * 1.3, arm_x = 2.3 + noise(rng);
        cloud.push_back(top + axis * arm_x + left * arm_y + la::Vec::UnitZ() * arm_z);
      }
      for (int j = 0; j < (test == 4 ? 8000 : 1200); ++j) {
        const double z = u() * 3.5 + 3.5, y = u() * 3, x = u() * 6;
        cloud.push_back(top + x * axis + y * left + z * la::Vec::UnitZ());
      }
      std::shuffle(cloud.begin(), cloud.end(), rng);

      // Disjoint truth gates, at most one candidate per wire. The one-sided
      // scenario expects rejection because the foot is not bracketed.
      const auto candidates = la::extract_wires(cloud, top, cfg);
      std::array<bool, 3> seen{};
      const int expected = positive ? 3 : 0;
      int matched = 0;
      for (const auto& w : candidates) {
        const la::Vec d = w.foot_world - top;
        const double angle = std::abs(std::remainder(w.yaw - yaw, la::pi));
        for (int i = 0; i < expected; ++i) {
          const double dy = std::abs(left.dot(d) - lateral[i]);
          const double dz = std::abs(d.z() - height[i]);
          if (seen[i] || !(dy < 0.10 && dz < 0.10 && angle < 3 * la::pi / 180)) continue;
          seen[i] = true;
          ++matched;
          if (i == 0) {
            ++hits;
            large_z += dz > 0.05;
            max_z = std::max(max_z, dz);
            max_y = std::max(max_y, dy);
            max_yaw = std::max(max_yaw, angle);
          }
          break;
        }
      }
      missing += expected - matched;
      unmatched += int(candidates.size()) - matched;
      bad += matched != expected || int(candidates.size()) != expected;
    }
    std::cout << scenarios[test] << ',' << frames << ',' << (positive ? 3 * frames : 0)
              << ',' << hits << ',' << large_z << ',' << missing << ',' << unmatched
              << ',' << bad << ',';
    if (hits) std::cout << max_z << ',' << max_y << ',' << max_yaw;
    else std::cout << "NA,NA,NA";
    std::cout << '\n';
    healthy &= bad == 0;
  }
  return healthy ? 0 : 1;
}
