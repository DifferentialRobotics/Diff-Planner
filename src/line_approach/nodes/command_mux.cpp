// The only source of px4ctrl commands: planner setpoints pass through, an approach replaces them.
#include "pilot.hpp"
#include "setpoint_msg.hpp"
#include "line_approach/command_switch.hpp"
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>
#include <Eigen/Geometry>
#include <cmath>

using namespace line_approach;
using namespace line_approach::timing;
using quadrotor_msgs::PositionCommand;

namespace {
class Mux {
 public:
  explicit Mux(ros::NodeHandle nh) : nh_(nh), pilot_(nh_) {
    pub_ = nh_.advertise<PositionCommand>("cmd", 1);
    source_pub_ = nh_.advertise<std_msgs::String>("source", 5, true);
    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh_.subscribe("odom", 2, &Mux::odom, this, hints);
    planner_sub_ = nh_.subscribe("planner", 1, &Mux::planner, this, hints);
    approach_sub_ = nh_.subscribe("approach", 1, &Mux::approach, this, hints);
    timer_ = control_time::every_tick(nh_, [this](const control_time::Event&) { step(Source::none); });
    announce();
  }

 private:
  Now clock() {
    const auto now = control_time::now();
    if (epoch_.changed(now)) {
      router_.reset_clock();
      odom_time_ = {};
      announce();
    }
    return now;
  }
  void odom(const nav_msgs::Odometry& m) {
    const auto now = clock();
    const auto& p = m.pose.pose.position;
    const auto& q = m.pose.pose.orientation;
    const Eigen::Vector3d position(p.x, p.y, p.z);
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (m.header.frame_id != "world" || !position.allFinite() ||
        !(std::abs(rotation.norm() - 1.0) <= 0.01) ||
        !odom_time_.accept(m.header.stamp.toNSec(), now, 100 * ms)) return;
    vehicle_.p = position;
    const auto R = rotation.normalized().toRotationMatrix();
    vehicle_.yaw = std::atan2(R(1, 0), R(0, 0));
  }
  void planner(const PositionCommand& m) { step(Source::planner, &m); }
  void approach(const PositionCommand& m) { step(Source::approach, &m); }

  void step(Source event, const PositionCommand* msg = nullptr) {
    const auto now = clock();
    std::optional<Setpoint> pose;
    if (odom_time_.fresh(now, 100 * ms)) pose = vehicle_;
    const auto out = router_.handle(now, pilot_.takeover(now), pose, event,
        msg ? msg->header.stamp.toNSec() : 0, msg ? from_msg(*msg) : Setpoint{},
        msg ? msg->trajectory_id : 0);
    if (out && msg) {
      if (event == Source::planner && !router_.blending()) {
        pub_.publish(*msg);
      } else {
        auto message = to_msg(*out, ++id_);
        message.header.stamp = msg->header.stamp;
        pub_.publish(message);
      }
    }
    announce();
  }
  void announce() {
    if (announced_ && *announced_ == router_.source()) return;
    announced_ = router_.source();
    std_msgs::String s;
    s.data = name(*announced_);
    source_pub_.publish(s);
    ROS_INFO("[command_mux] source: %s", s.data.c_str());
  }

  ros::NodeHandle nh_;
  Pilot pilot_;
  CommandRouter router_;
  Setpoint vehicle_;
  Epoch epoch_;
  Stream odom_time_;
  std::optional<Source> announced_;
  uint32_t id_ = 0;
  ros::Publisher pub_, source_pub_;
  ros::Subscriber odom_sub_, planner_sub_, approach_sub_;
  control_time::Timer timer_;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "command_mux");
  Mux mux{ros::NodeHandle("~")};
  ros::spin();
}
