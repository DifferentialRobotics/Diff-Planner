// Registered cloud + odometry (+ rectified colour image) -> LineSighting.
#include "control_time.hpp"
#include "line_approach/perception.hpp"
#include "line_approach/ros_convert.hpp"
#include <line_approach/LineSighting.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>
#include <deque>

using namespace line_approach;

namespace {
// Nearest header time within max_skew, or null.
template <class Msg>
typename Msg::ConstPtr nearest(const std::deque<typename Msg::ConstPtr>& samples,
                               const ros::Time& t, double max_skew) {
  typename Msg::ConstPtr best;
  double distance = max_skew;
  for (const auto& s : samples) {
    const double d = std::abs((s->header.stamp - t).toSec());
    if (d <= distance) { distance = d; best = s; }
  }
  return best;
}
template <class Ptr>
void keep(std::deque<Ptr>& samples, const Ptr& m, double seconds) {
  if (!samples.empty() && m->header.stamp < samples.back()->header.stamp) samples.clear();
  samples.push_back(m);
  while ((m->header.stamp - samples.front()->header.stamp).toSec() > seconds) samples.pop_front();
}

class Detector {
 public:
  explicit Detector(ros::NodeHandle nh) : nh_(nh), cfg_(config(nh)), perception_(cfg_) {
    nh_.param("imu_is_body", imu_is_body_, false);
    pub_ = nh_.advertise<LineSighting>("sighting", 5);
    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("odom", 400,
        [this](const nav_msgs::OdometryConstPtr& m) { keep(odom_, m, 1.0); process(); }, {}, hints);
    if (cfg_.enable_vision)
      image_sub_ = nh_.subscribe<sensor_msgs::Image>("image", 2,
          [this](const sensor_msgs::ImageConstPtr& m) { keep(images_, m, 0.5); process(); }, {}, hints);
    reset_sub_ = nh_.subscribe<std_msgs::Empty>("reset", 1,
        [this](const std_msgs::EmptyConstPtr&) { perception_.reset(); });
    cloud_sub_ = nh_.subscribe("cloud", 1, &Detector::cloud, this, hints);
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

  void cloud(const sensor_msgs::PointCloud2ConstPtr& m) {
    pending_ = m;
    arrived_ = control_time::Time::now();
    process();
  }

  // Odometry or an image of the same instant may arrive just after the cloud: wait briefly.
  void process() {
    if (!pending_) return;
    const auto& t = pending_->header.stamp;
    const bool paired = nearest<nav_msgs::Odometry>(odom_, t, cfg_.max_skew) &&
        (!cfg_.enable_vision || nearest<sensor_msgs::Image>(images_, t, cfg_.max_skew));
    if (!paired && (control_time::Time::now() - arrived_).toSec() < 0.06) return;
    const auto cloud = pending_;
    pending_.reset();
    detect(cloud);
  }

  void detect(const sensor_msgs::PointCloud2ConstPtr& m) {
    const auto start = ros::SteadyTime::now();
    LineSighting out;
    out.header.stamp = m->header.stamp;
    out.header.frame_id = "world";
    out.status = "no_odometry";
    out.corridor_clear = false;
    try {
      if (const auto odom = nearest<nav_msgs::Odometry>(odom_, m->header.stamp, cfg_.max_skew)) {
        Frame frame;
        frame.stamp = m->header.stamp.toSec();
        frame.world_from_body = body_pose(*odom, imu_is_body_);
        unpack_cloud(*m, frame, imu_is_body_);
        if (cfg_.enable_vision)
          if (const auto image = nearest<sensor_msgs::Image>(images_, m->header.stamp, cfg_.max_skew)) {
            frame.bgr = bgr_image(*image, cfg_.camera);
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
    out.core_ms = (ros::SteadyTime::now() - start).toSec() * 1000;
    pub_.publish(out);
  }

  ros::NodeHandle nh_;
  Config cfg_;
  Perception perception_;
  bool imu_is_body_ = false;
  std::deque<nav_msgs::OdometryConstPtr> odom_;
  std::deque<sensor_msgs::ImageConstPtr> images_;
  sensor_msgs::PointCloud2ConstPtr pending_;
  control_time::Time arrived_;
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
