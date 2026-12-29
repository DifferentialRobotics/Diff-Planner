#pragma once
#include "line_approach/types.hpp"
#include <vector>

namespace line_approach {
struct Example {
  Frame frame;
  double gap, lateral, yaw_error;
  Vec foot;
};
struct Post { Vec base; double radius, height; };  // a vertical cylinder in the way
// Independent geometry and annotations. The detector receives only frame + config.
struct Sensor {
  bool mid360 = false;     // false: legacy dense, level-mounted benchmark
  double tilt = pi / 12;   // nose-down lidar mount, faster-lio mid360.yaml extrinsic_R
  double wire_d = 0.018;   // m. Beam footprint is ignored, so returns are a lower estimate
  int rays = 6667;         // 200k points/s at 10 Hz, point_filter_num = 3
  bool target = true;      // false removes only the target wire
  bool intruder = false;   // adds a wire 0.6 m beside the target, 0.5 m lower
  int stray = 15;          // sporadic airborne returns per frame
  std::vector<Post> posts;  // seen by the mid360 model only
};
Config survey(int seed, bool vision, const Sensor& sensor = {});
// Vehicle placement relative to the target wire. Offsets as reported by the detector.
struct View { double station, lateral, gap, yaw_error, roll, pitch; };
View view_from(int seed, const Pose& world_from_body, const Vec& robot_top_body);
Example render(int seed, int tick, const View& view, bool vision, const Sensor& sensor = {});
Example make_scene(int seed, int tick, double gap, bool vision, const Sensor& sensor = {});
}  // namespace line_approach
