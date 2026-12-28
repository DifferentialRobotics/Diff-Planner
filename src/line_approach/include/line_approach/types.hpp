#pragma once

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace line_approach {
using Vec = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;
using Cloud = std::vector<Vec>;
inline constexpr double pi = 3.14159265358979323846;
inline constexpr double nan_value = std::numeric_limits<double>::quiet_NaN();

// All world quantities use a local gravity-aligned ENU convention. Body is FLU.
struct Camera {
  double fx = 450, fy = 450, cx = 319.5, cy = 239.5;
  int width = 640, height = 480;
  // Optical axes right, down, forward. Default upward with image top at body +X.
  Pose body_from_camera = [] {
    Pose t = Pose::Identity();
    t.linear() << 0,-1,0, 1,0,0, 0,0,1;
    return t;
  }();
};

struct Config {
  bool enable_vision = true;
  Camera camera;
  Vec robot_top_body = Vec(0, 0, 0.3);
  // Surveyed point near target span and approximate horizontal direction.
  Vec prior_world = Vec(0, 0, 4);
  double prior_yaw = 0;
  double prior_lateral_gate = 0.65, prior_height_gate = 0.65;
  double prior_yaw_gate = 0.35, ambiguity_margin = 0.20;
  double roi_along = 6.0, roi_cross = 3.0, roi_above = 7.0;
  double inlier_m = 0.045, min_span = 2.2;
  int min_inliers = 16;
  double min_side_fraction = 0.20;  // share of returns required on each side of the foot
  // Longest history of registered returns fitted together. Zero fits each scan on its
  // own. While tracking, the window shrinks to what window_inliers returns need.
  double window_s = 0;
  int window_inliers = 120;
  double vision_range = 2.0, vision_lateral_gate = 0.10, vision_yaw_gate = 0.10;
  double max_skew = 0.05, max_age = 0.30;
  int confirm_frames = 3;
  double corridor_radius = 1.0;  // another wire this close sideways blocks the climb
};

struct Frame {
  double stamp = 0;             // seconds, nonnegative, monotone
  Pose world_from_body = Pose::Identity();
  Cloud points_world;
  cv::Mat bgr;                  // rectified CV_8UC3
  double image_stamp = nan_value;
};

struct Wire {
  Vec foot_world; // horizontal closest point to robot top, with fitted z
  double yaw;     // tangent, radians, oriented along prior
  double sag;     // quadratic coefficient (1/m)
  double slope;   // vertical slope along the tangent at the foot
  double span;
  int inliers;
  double rms;
};

struct Vision {
  bool found = false;
  double lateral = nan_value;   // metres along horizontal left normal of estimated wire
  double yaw = nan_value;       // in world, nearest pi-equivalent to lidar
  int support = 0;
};

// The prior selects the target AFTER fitting. Return all supported wire candidates.
// An optional previous estimate adds one starting point. It passes the same checks.
std::vector<Wire> extract_wires(const Cloud& world, const Vec& top, const Config& cfg,
                                const Wire* previous = nullptr);
Vision detect_image(const Frame& frame, const Wire& lidar, const Config& cfg);

}  // namespace line_approach
