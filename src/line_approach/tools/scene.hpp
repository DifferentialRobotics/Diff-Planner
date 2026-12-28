#pragma once
#include "line_approach/types.hpp"

namespace line_approach {
struct Example {
  Frame frame;
  double gap, lateral, yaw_error;
  Vec foot;
};
// Independent geometry and annotations. The detector receives only frame + config.
Config survey(int seed, bool vision);
Example make_scene(int seed, int tick, double gap, bool vision);
}  // namespace line_approach
