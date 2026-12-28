#include "line_approach/perception.hpp"
#include "line_approach/bag.hpp"
#include "scene.hpp"
#include <sys/resource.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace line_approach {
Config load_config(const std::string& path);

namespace {
struct Stats {
  int frames = 0, tracking = 0, correct = 0, wrong_wire = 0, off_target = 0;
  std::vector<double> times, lidar_times, image_times, lateral, gap, yaw;
  void record(const Result& r, const Example* truth, double ms) {
    ++frames;
    times.push_back(ms);
    if (std::isfinite(r.lidar_ms)) lidar_times.push_back(r.lidar_ms);
    if (std::isfinite(r.vision_ms)) image_times.push_back(r.vision_ms);
    if (r.status == Status::tracking) ++tracking;
    if (!truth || r.status != Status::confirmed) return;
    const double dy = r.lateral - truth->lateral;
    const double dz = r.gap - truth->gap;
    const double da = std::abs(std::remainder(r.yaw_error - truth->yaw_error, pi)) * 180 / pi;
    // Classify independently of the prior. Companions have distinct offsets at this station.
    const double target = std::hypot(dy, dz);
    if (std::min(std::hypot(dy + 1.2, dz + 0.83), std::hypot(dy + 2.15, dz + 0.32)) < target) {
      ++wrong_wire;
    } else if (target > 0.15 || da > 5) {
      ++off_target;
    } else {
      ++correct;
    }
    lateral.push_back(std::abs(dy));
    gap.push_back(std::abs(dz));
    yaw.push_back(da);
  }
};

double percentile(std::vector<double> v, double q) {
  if (v.empty()) return nan_value;
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(std::ceil(q * v.size())) - 1];
}

void print(const Stats& s, const std::string& distance) {
  std::cout << distance << ',' << s.frames << ',' << s.tracking << ',' << s.correct
            << ',' << s.wrong_wire << ',' << s.off_target << ',' << 100.0 * s.correct / s.frames
            << ',' << percentile(s.lateral, .95) << ',' << percentile(s.gap, .95)
            << ',' << percentile(s.yaw, .95) << ',' << percentile(s.times, .5)
            << ',' << percentile(s.times, .95) << ',' << percentile(s.times, 1)
            << ',' << percentile(s.lidar_times, .95) << ',' << s.image_times.size()
            << ',' << percentile(s.image_times, .95) << '\n';
}

void run_frame(Perception& p, const Frame& f, int seed, const Example* truth,
               Stats& stats, Stats& all, std::ofstream& csv) {
  const auto start = std::chrono::steady_clock::now();
  const auto r = p.update(f);
  const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
  stats.record(r, truth, ms);
  all.record(r, truth, ms);
  if (!csv.is_open()) return;
  csv << seed << ',' << std::setprecision(17) << f.stamp << ',' << name(r.status)
      << ',' << r.candidates << ',' << r.hits << ',' << r.inliers << ',' << r.rms
      << ',' << r.lateral << ',' << r.gap << ',' << r.yaw_error
      << ',' << r.foot_world.x() << ',' << r.foot_world.y() << ',' << r.foot_world.z()
      << ',' << r.vision.support << ',' << r.vision.lateral << ',' << r.vision.yaw
      << ',' << ms << ',' << r.lidar_ms << ',' << r.vision_ms
      << ',' << (truth ? truth->lateral : nan_value)
      << ',' << (truth ? truth->gap : nan_value) << ',' << (truth ? truth->yaw_error : nan_value)
      << '\n';
}
}  // namespace

int evaluate(int argc, char** argv) {
  BagOptions opt;
  std::string path, yaml, output;
  bool synthetic = false, lidar_only = false;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    auto value = [&]() -> std::string {
      if (++i >= argc) throw std::invalid_argument("missing value for " + key);
      return argv[i];
    };
    if (key == "--synthetic") synthetic = true;
    else if (key == "--bag") path = value();
    else if (key == "--config") yaml = value();
    else if (key == "--csv") output = value();
    else if (key == "--lidar-only") lidar_only = true;
    else if (key == "--cloud") opt.cloud_topic = value();
    else if (key == "--odom") opt.odom_topic = value();
    else if (key == "--image") opt.image_topic = value();
    else if (key == "--imu-is-body") opt.imu_is_body = true;
    else throw std::invalid_argument("unknown argument: " + key);
  }
  if (synthetic != path.empty() || (synthetic && !yaml.empty()) ||
      (!synthetic && (yaml.empty() || output.empty())))
    throw std::invalid_argument("line_eval (--synthetic | --bag FILE --config YAML --csv OUT) "
                                "[--lidar-only] [--cloud TOPIC --odom TOPIC --image TOPIC --imu-is-body]");
  std::ofstream csv;
  if (!output.empty()) {
    if (std::ifstream(output).good()) throw std::invalid_argument("CSV already exists: " + output);
    csv.exceptions(std::ios::failbit | std::ios::badbit);
    csv.open(output);
    csv << "seed,stamp,status,candidates,hits,inliers,rms_m,lateral_m,gap_m,yaw_error_rad,"
           "foot_x,foot_y,foot_z,vision_support,vision_lateral_m,vision_world_yaw_rad,core_ms,lidar_ms,vision_ms,"
           "true_lateral_m,true_gap_m,true_yaw_error_rad\n";
  }
  Stats all;
  bool ok = true;
  std::cout << std::fixed << std::setprecision(6);
  if (synthetic) {
    std::cout << "gap_m,frames,warmup,correct,wrong_wire,off_target,correct_pct,"
                 "p95_abs_lateral_m,p95_abs_gap_m,p95_abs_yaw_deg,p50_ms,p95_ms,max_ms,"
                 "lidar_p95_ms,vision_frames,vision_p95_ms\n";
    for (double gap : {1.0, 1.5, 2.0, 3.0, 4.0, 5.0}) {
      Stats bin;
      for (int seed = 1; seed <= 12; ++seed) {
        Perception tracker(survey(seed, !lidar_only));
        for (int frame = 0; frame < 60; ++frame) {
          const auto ex = make_scene(seed, frame, gap, !lidar_only);
          run_frame(tracker, ex.frame, seed, &ex, bin, all, csv);
        }
      }
      print(bin, std::to_string(gap));
      ok &= bin.correct * 100 >= 95 * bin.frames && !bin.wrong_wire && !bin.off_target;
    }
    print(all, "ALL");
  } else {
#ifdef LINE_WITH_ROSBAG
    Config cfg = load_config(yaml);
    if (lidar_only) cfg.enable_vision = false;
    Perception tracker(cfg);
    Stats replay;
    read_bag(path, cfg, opt, [&](const Frame& frame) {
      run_frame(tracker, frame, -1, nullptr, replay, all, csv);
    });
    std::cout << "replayed=" << replay.frames << " core_p95_ms=" << percentile(replay.times, .95)
              << " unlabelled: inspect CSV, no accuracy claim\n";
#else
    throw std::runtime_error("Rebuild with LINE_WITH_ROSBAG=ON");
#endif
  }
  if (csv.is_open()) csv.close();
  struct rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) == 0)
    std::cerr << "Linux process peak RSS (KiB): " << usage.ru_maxrss << '\n';
  return ok ? 0 : 2;
}
}  // namespace line_approach

int main(int argc, char** argv) {
  try {
    return line_approach::evaluate(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
