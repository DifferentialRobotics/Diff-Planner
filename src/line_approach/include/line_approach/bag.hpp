#pragma once

#include "line_approach/types.hpp"

#include <functional>

namespace line_approach {

struct BagOptions {
  // The world cloud is voxelised at 0.5 m by default, too coarse for a wire.
  std::string cloud_topic = "/laserMapping/cloud_registered_body";
  std::string odom_topic = "/ekf/ekf_odom";
  std::string image_topic = "/camera/color/image_raw";
  bool imu_is_body = false;  // Caller has verified identity rotation AND translation.
};

// Offline only. Topic header times must share a clock and advance in bag order.
// Uses the nearest odometry/image within max_skew. No pose means no usable frame.
// Missing/stale colour remains empty so the evaluator can report it explicitly.
void read_bag(const std::string& path, const Config& cfg, const BagOptions& options,
              const std::function<void(const Frame&)>& emit);

}  // namespace line_approach
