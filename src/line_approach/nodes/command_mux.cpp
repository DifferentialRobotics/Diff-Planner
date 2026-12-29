// The only source of px4ctrl commands: planner setpoints pass through, an approach replaces them.
#include "pilot.hpp"
#include "setpoint_msg.hpp"
#include "line_approach/command_switch.hpp"
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>
#include <algorithm>
#include <cmath>

using namespace line_approach;
using quadrotor_msgs::PositionCommand;

namespace {
class Mux {
 public:
  explicit Mux(ros::NodeHandle nh) : nh_(nh), pilot_(nh_) {
    pub_ = nh_.advertise<PositionCommand>("cmd", 50);
    source_pub_ = nh_.advertise<std_msgs::String>("source", 5, true);
    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh_.subscribe("odom", 10, &Mux::odom, this, hints);
    planner_sub_ = nh_.subscribe("planner", 50, &Mux::planner, this, hints);
    approach_sub_ = nh_.subscribe("approach", 50, &Mux::approach, this, hints);
    timer_ = control_time::every_tick(nh_, [this](const control_time::Event&) { step(Source::none); });
    announce();
  }

 private:
  static bool recent(const control_time::Time& t, const control_time::Time& now) {
    return !t.isZero() && (now - t).toSec() < 0.1;
  }
  void odom(const nav_msgs::Odometry& m) {
    const auto& p = m.pose.pose.position;
    const auto& q = m.pose.pose.orientation;
    vehicle_.p << p.x, p.y, p.z;
    vehicle_.yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    odom_time_ = control_time::Time::now();
  }
  void planner(const PositionCommand& m) {
    const auto now = control_time::Time::now();
    auto next = from_msg(m);
    // traj_server fills yaw_dot with a heading, so derive the rate from successive headings.
    const double dt = (now - planner_time_).toSec();
    next.yaw_rate = recent(planner_time_, now) && dt > 1e-3
        ? std::clamp(std::remainder(next.yaw - planner_.yaw, 2 * M_PI) / dt, -3.2, 3.2) : 0.0;
    planner_ = next;
    planner_msg_ = m;
    planner_time_ = now;
    step(Source::planner);
  }
  void approach(const PositionCommand& m) {
    approach_ = from_msg(m);
    approach_stamp_ = m.header.stamp;
    approach_time_ = control_time::Time::now();
    step(Source::approach);
  }

  // Called for every message and at 100 Hz, so a takeover or a dead source is noticed at once.
  void step(Source event) {
    const auto now = control_time::Time::now();
    SwitchInput in;
    in.stamp = now.toSec();
    in.takeover = pilot_.takeover(now);
    if (recent(odom_time_, now)) in.vehicle = vehicle_;
    if (recent(planner_time_, now)) in.planner = planner_;
    if (recent(approach_time_, now)) in.approach = approach_;
    // Forward new setpoints of the source in charge. Otherwise act only when that source is lost.
    const Source current = switch_.source();
    const bool due = in.approach ? event == Source::approach : event == Source::planner;
    const bool lost = (current == Source::approach && (in.takeover || !in.approach)) ||
                      (current == Source::planner && !in.approach && !in.planner);
    if (!due && !lost) return;
    const auto out = switch_.update(in);
    if (out) {
      const bool verbatim = switch_.source() == Source::planner && !switch_.blending();
      if (verbatim) {
        pub_.publish(planner_msg_);
      } else {
        auto message = to_msg(*out, ++id_);
        // A queued pair can arrive in one spin. Keep each new reference's sample time,
        // even during blending. The watchdog still uses the monotonic arrival time.
        if (event == Source::planner && switch_.source() == Source::planner)
          message.header.stamp = planner_msg_.header.stamp;
        if (event == Source::approach && switch_.source() == Source::approach)
          message.header.stamp = approach_stamp_;
        pub_.publish(message);
      }
    }
    announce();
  }
  void announce() {
    if (announced_ && *announced_ == switch_.source()) return;
    announced_ = switch_.source();
    std_msgs::String s;
    s.data = name(*announced_);
    source_pub_.publish(s);
    ROS_INFO("[command_mux] source: %s", s.data.c_str());
  }

  ros::NodeHandle nh_;
  Pilot pilot_;
  CommandSwitch switch_;
  Setpoint planner_, approach_, vehicle_;
  PositionCommand planner_msg_;
  ros::Time approach_stamp_;
  control_time::Time planner_time_, approach_time_, odom_time_;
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
