// Registered cloud + odometry (+ rectified colour image) -> LineSighting.
#include "control_time.hpp"
#include "line_approach/perception.hpp"
#include "line_approach/ros_convert.hpp"
#include <line_approach/LineSighting.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <cmath>

using namespace line_approach;

namespace {
using namespace timing;
class Detector {
 public:
  explicit Detector(ros::NodeHandle nh) : nh_(nh), cfg_(config(nh)), perception_(cfg_) {
    nh_.param("imu_is_body", imu_is_body_, false);
    pub_ = nh_.advertise<LineSighting>("sighting", 5);
    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("odom", 400,
        [this](const nav_msgs::OdometryConstPtr& m) { odom(m); }, {}, hints);
    if (cfg_.enable_vision)
      image_sub_ = nh_.subscribe<sensor_msgs::Image>("image", 3,
          [this](const sensor_msgs::ImageConstPtr& m) { image(m); }, {}, hints);
    reset_sub_ = nh_.subscribe<std_msgs::Empty>("reset", 1,
        [this](const std_msgs::EmptyConstPtr&) { reset(); });
    cloud_sub_ = nh_.subscribe("cloud", 3, &Detector::cloud, this, hints);
    timer_ = control_time::every_tick(nh_, [this](const control_time::Event&) { process(); });
  }

 private:
  static Config config(ros::NodeHandle& nh) {
    std::string path;
    if (!nh.getParam("config", path)) throw std::invalid_argument("~config is required");
    Config c = load_config(path);
    nh.param("enable_vision", c.enable_vision, c.enable_vision);
    return c;
  }

  void reset() {
    perception_.reset();
    pending_ = {};
    odom_.clear();
    images_.clear();
  }
  Now clock() {
    const auto now = control_time::now();
    if (epoch_.changed(now)) reset();
    return now;
  }
  void odom(const nav_msgs::OdometryConstPtr& m) {
    const auto now = clock();
    const Ns stamp = m->header.stamp.toNSec();
    if (stamp <= now.ros + max_age_) odom_.add(stamp, m);
    if (pending_.front()) process();
  }
  void image(const sensor_msgs::ImageConstPtr& m) {
    const auto now = clock();
    const Ns stamp = m->header.stamp.toNSec();
    if (stamp <= now.ros + max_age_ && m->data.size() <= max_payload) {
      images_.add(stamp, m);
      images_.limit_bytes(2 * max_payload, [](const auto& im) { return im->data.size(); });
    }
    if (pending_.front()) process();
  }
  void cloud(const sensor_msgs::PointCloud2ConstPtr& m) {
    const auto now = clock();
    const Ns t = m->header.stamp.toNSec();
    if (m->data.size() <= max_payload && t <= now.ros + max_age_ && now.ros - t < max_age_)
      pending_.push(t, now.control, m);
    process();
  }

  // Each cloud has a fixed deadline. Pass the chosen samples directly to detect().
  void process() {
    const auto now = clock();
    while (const auto* item = pending_.front()) {
      const Ns t = item->stamp;
      const Ns waited = now.control - item->arrival;
      const bool expired = waited >= decltype(pending_)::wait;
      const bool ahead = t > now.ros + Stream::lead;
      if (now.ros - t >= max_age_ || waited >= max_age_ || (expired && ahead)) {
        pending_.pop();
        continue;
      }
      // If the last sample precedes the cloud, a closer one may still arrive.
      if (!expired && (ahead || !odom_.reached(t) || (cfg_.enable_vision && !images_.reached(t)))) return;
      const auto odom = odom_.nearest(t, skew_);
      const auto image = cfg_.enable_vision ? images_.nearest(t, skew_) : sensor_msgs::ImageConstPtr{};
      if ((!odom || (cfg_.enable_vision && !image)) && !expired) return;
      const auto cloud = item->value;
      pending_.pop();
      detect(cloud, odom, image);
      return;  // give other subscribers a turn between expensive detections
    }
  }

  void detect(const sensor_msgs::PointCloud2ConstPtr& m, const nav_msgs::OdometryConstPtr& odom,
              const sensor_msgs::ImageConstPtr& image) {
    const auto start = ros::SteadyTime::now();
    LineSighting out;
    out.header.stamp = m->header.stamp;
    out.header.frame_id = "world";
    out.status = "no_odometry";
    out.corridor_clear = false;
    Frame frame;
    frame.points_world.swap(points_);
    try {
      if (odom) {
        frame.stamp = m->header.stamp.toSec();
        frame.world_from_body = body_pose(*odom, imu_is_body_);
        unpack_cloud(*m, frame, imu_is_body_);
        if (image) {
          frame.bgr = read_bgr_view(*image, cfg_.camera);  // image lives through update()
          frame.image_stamp = image->header.stamp.toSec();
        }
        const auto r = perception_.update(frame);
        out.status = name(r.status);
        out.confirmed = r.status == Status::confirmed;
        out.inconsistent = r.status == Status::inconsistent;
        if (out.confirmed) {
          const auto& R = frame.world_from_body.linear();
          out.corridor_clear = r.corridor_clear;
          out.foot.x = r.foot_world.x(); out.foot.y = r.foot_world.y(); out.foot.z = r.foot_world.z();
          out.yaw = std::remainder(r.yaw_error + std::atan2(R(1, 0), R(0, 0)), 2 * pi);
          out.gap = r.gap;
          out.lateral = r.lateral;
        }
      }
    } catch (const std::exception& e) {
      out.status = "bad_input";
      out.confirmed = false;
      ROS_ERROR_THROTTLE(1.0, "[line_detector] %s", e.what());
    }
    frame.points_world.swap(points_);
    out.core_ms = (ros::SteadyTime::now() - start).toSec() * 1000;
    pub_.publish(out);
  }

  ros::NodeHandle nh_;
  Config cfg_;
  Perception perception_;
  Cloud points_;
  bool imu_is_body_ = false;
  static constexpr std::size_t max_payload = 64u * 1024 * 1024;  // same bound as bag input
  const Ns skew_ = std::llround(cfg_.max_skew * 1e9), max_age_ = std::llround(cfg_.max_age * 1e9);
  Epoch epoch_;
  History<nav_msgs::OdometryConstPtr> odom_{1000 * ms, 400};
  History<sensor_msgs::ImageConstPtr> images_{500 * ms, 20};
  Pending<sensor_msgs::PointCloud2ConstPtr> pending_;
  control_time::Timer timer_;
  ros::Publisher pub_;
  ros::Subscriber odom_sub_, image_sub_, reset_sub_, cloud_sub_;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "line_detector");
  try {
    Detector node{ros::NodeHandle("~")};
    ros::spin();
  } catch (const std::exception& e) {
    ROS_FATAL("[line_detector] %s", e.what());
    return 1;
  }
}
