#pragma once

#include <Eigen/Core>
#include <limits>
#include <optional>

// Terminal approach controller. No ROS, no OpenCV. World frame is gravity-aligned ENU.
namespace line_approach {

struct Setpoint {
  Eigen::Vector3d p = Eigen::Vector3d::Zero(), v = Eigen::Vector3d::Zero(),
                  a = Eigen::Vector3d::Zero();
  double yaw = 0, yaw_rate = 0;
};

struct Vehicle {
  Eigen::Vector3d p = Eigen::Vector3d::Zero(), v = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();  // world from body
};

// One perception result. foot is the wire point nearest the robot top.
struct Sighting {
  double stamp = 0;
  bool confirmed = false, inconsistent = false, corridor_clear = true;
  Eigen::Vector3d foot = Eigen::Vector3d::Zero();
  double yaw = 0;
};

enum class Phase { idle, search, align, ascend, hover, retreat, done };
enum class Reason { none, finished, no_line, line_lost, lateral, inconsistent, corridor, gap,
                    fence, abort, takeover, odometry, refused, timeout };
const char* name(Phase phase);
const char* name(Reason reason);

struct ApproachConfig {
  Eigen::Vector3d robot_top_body = Eigen::Vector3d(0, 0, 0.3);
  double target_gap = 1.0, min_gap = 0.6;
  double gap_margin = 0.15;       // commands stop this much short of min_gap
  // Commanded. The vehicle limits are 0.3 and 0.1 m/s; the rest is tracking error and wind.
  double max_climb = 0.22, final_climb = 0.035, final_zone = 1.0;
  double max_far = 0.5, max_near = 0.2;               // horizontal, align and ascend/hover
  double max_accel_xy = 0.20, max_accel_z = 0.22;     // combined below 0.3 m/s^2
  double max_yaw_rate = 0.3, max_yaw_accel = 0.5;
  double align_lateral = 0.05, align_yaw = 0.0523598775598, align_hold = 2.0;
  double abort_lateral = 0.25, lost_near = 0.3, lost_far = 1.0;
  double max_age = 0.3;           // older sightings are discarded on arrival
  double search_timeout = 20, align_timeout = 60;
  double trim_rate = 0.3, max_trim_xy = 0.20, max_trim_z = 0.12;
  // Vertical plane bounding the permitted side. The normal points into the permitted side.
  // It has no default: the controller refuses to be built without one.
  Eigen::Vector3d fence_point = Eigen::Vector3d::Zero(), fence_normal = Eigen::Vector3d::Zero();
};

struct ApproachInput {
  double stamp = 0;
  bool odometry_ok = false;
  Vehicle vehicle;
  bool start = false, finish = false, abort = false, takeover = false;
  Setpoint reference;  // last setpoint published by the planner
  std::optional<Sighting> sighting;
};

struct ApproachOutput {
  bool active = false;  // publish the setpoint only while true
  Setpoint setpoint;
  Phase phase = Phase::idle;
  Reason reason = Reason::none;
  bool limited = false;  // the final gap or fence limiter altered this setpoint
  double gap = std::numeric_limits<double>::quiet_NaN(), lateral = gap, yaw_error = gap;
};

class Approach {
 public:
  explicit Approach(const ApproachConfig& config);
  ApproachOutput update(const ApproachInput& input);
  void release();  // the planner owns the vehicle again

 private:
  struct Line { Eigen::Vector3d point; double yaw, floor; };
  void observe(const Sighting& s, double now);
  void go(Phase phase, double now);
  void retreat(Reason reason, double now);
  Eigen::Vector3d top_offset(double yaw) const;

  ApproachConfig cfg_;
  Phase phase_ = Phase::idle;
  Reason reason_ = Reason::none;
  Setpoint sp_;
  std::optional<Line> line_;
  Eigen::Vector3d hold_ = Eigen::Vector3d::Zero(), trim_ = Eigen::Vector3d::Zero();
  double last_ = -1, entered_ = 0, aligned_since_ = 0, seen_ = 0, sighting_stamp_ = -1;
  double start_z_ = 0;
  int sightings_ = 0, blocked_ = 0;
  bool last_start_ = false, inconsistent_ = false;
};

// Moves command ownership to another source without a step in position, velocity or yaw.
class Handover {
 public:
  Handover(const Setpoint& from, const Setpoint& to);
  Setpoint step(const Setpoint& to, double dt);
  bool settled() const;

 private:
  Setpoint offset_;
};

}  // namespace line_approach
