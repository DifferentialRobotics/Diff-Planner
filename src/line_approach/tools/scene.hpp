#pragma once
#include "line_approach/types.hpp"

namespace line_approach {
struct Example {
  Frame frame;
  double gap, lateral, yaw_error;
  Vec foot;
};
// Independent geometry and annotations. The detector receives only frame + config.
struct Sensor {
  bool mid360 = false;     // false: legacy dense, level-mounted benchmark
  double tilt = pi / 12;   // nose-down lidar mount, faster-lio mid360.yaml extrinsic_R
  double wire_d = 0.018;   // m. Beam footprint is ignored, so returns are a lower estimate
  int rays = 6667;         // 200k points/s at 10 Hz, point_filter_num = 3
  bool target = true;      // false removes only the target wire
};
Config survey(int seed, bool vision, const Sensor& sensor = {});
Example make_scene(int seed, int tick, double gap, bool vision, const Sensor& sensor = {});
}  // namespace line_approach
