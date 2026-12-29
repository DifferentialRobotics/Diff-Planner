// Runs the approach controller at 100 Hz. Publishes setpoints only while it is active.
#include "pilot.hpp"
#include "setpoint_msg.hpp"
#include "line_approach/ros_convert.hpp"
#include <line_approach/ApproachStatus.h>
#include <line_approach/LineSighting.h>
#include <std_msgs/Empty.h>
#include <std_srvs/Trigger.h>
#include <map>

using namespace line_approach;
using quadrotor_msgs::PositionCommand;

namespace {
ApproachConfig load(ros::NodeHandle& nh) {
  ApproachConfig c;
  std::string path;
  if (!nh.getParam("config", path)) throw std::invalid_argument("~config is required");
  c.robot_top_body = load_config(path).robot_top_body;  // one source for both nodes
  const std::map<std::string, double*> scalars{
      {"target_gap", &c.target_gap}, {"min_gap", &c.min_gap}, {"gap_margin", &c.gap_margin},
      {"max_climb", &c.max_climb}, {"final_climb", &c.final_climb}, {"final_zone", &c.final_zone},
      {"max_far", &c.max_far}, {"max_near", &c.max_near}, {"max_accel_xy", &c.max_accel_xy},
      {"max_accel_z", &c.max_accel_z}, {"max_yaw_rate", &c.max_yaw_rate},
      {"max_yaw_accel", &c.max_yaw_accel}, {"align_lateral", &c.align_lateral},
      {"align_yaw", &c.align_yaw}, {"align_hold", &c.align_hold},
      {"abort_lateral", &c.abort_lateral}, {"lost_near", &c.lost_near}, {"lost_far", &c.lost_far},
      {"max_age", &c.max_age}, {"search_timeout", &c.search_timeout},
      {"align_timeout", &c.align_timeout}, {"trim_rate", &c.trim_rate},
      {"max_trim_xy", &c.max_trim_xy}, {"max_trim_z", &c.max_trim_z}};
  // A misspelt safety limit must not fall back to its default unnoticed.
  XmlRpc::XmlRpcValue all;
  if (!nh.getParam("approach", all) || all.getType() != XmlRpc::XmlRpcValue::TypeStruct)
    throw std::invalid_argument("~approach parameters are required, including the fence");
  for (auto& entry : all) {
    const std::string key = "approach/" + entry.first;
    const auto scalar = scalars.find(entry.first);
    std::vector<double> v;
    if (scalar != scalars.end()) {
      if (!nh.getParam(key, *scalar->second)) throw std::invalid_argument(key + " must be a number");
    } else if (entry.first == "fence_point" || entry.first == "fence_normal") {
      if (!nh.getParam(key, v) || v.size() != 3) throw std::invalid_argument(key + " needs three numbers");
      (entry.first == "fence_point" ? c.fence_point : c.fence_normal) = Eigen::Vector3d(v[0], v[1], v[2]);
    } else {
      throw std::invalid_argument("unknown parameter " + key);
    }
  }
  if (!nh.hasParam("approach/fence_point") || !nh.hasParam("approach/fence_normal"))
    throw std::invalid_argument("fence_point and fence_normal must be surveyed on site");
  return c;
}

class Node {
 public:
  explicit Node(ros::NodeHandle nh) : nh_(nh), control_(load(nh)), pilot_(nh_) {
    cmd_pub_ = nh_.advertise<PositionCommand>("cmd", 10);
    status_pub_ = nh_.advertise<ApproachStatus>("status", 10);
    reset_pub_ = nh_.advertise<std_msgs::Empty>("reset_detector", 1);
    const auto hints = ros::TransportHints().tcpNoDelay();
    odom_sub_ = nh_.subscribe("odom", 10, &Node::odom, this, hints);
    sighting_sub_ = nh_.subscribe("sighting", 5, &Node::sighting, this, hints);
    sent_sub_ = nh_.subscribe("sent", 10, &Node::sent, this, hints);
    start_ = nh_.advertiseService("start", &Node::on_start, this);
    finish_ = nh_.advertiseService("finish", &Node::on_finish, this);
    abort_ = nh_.advertiseService("abort", &Node::on_abort, this);
    timer_ = control_time::every_tick(nh_, [this](const control_time::Event& event) { tick(event); });
    ROS_INFO("[approach] ready");
  }

 private:
  using Request = std_srvs::Trigger::Request;
  using Response = std_srvs::Trigger::Response;
  static bool recent(const control_time::Time& t, const control_time::Time& now, double limit) {
    return !t.isZero() && (now - t).toSec() < limit;
  }
  static bool reply(Response& res, bool ok, const char* text) {
    res.success = ok;
    res.message = text;
    if (!ok) ROS_WARN("[approach] request refused: %s", text);
    return true;
  }

  void odom(const nav_msgs::Odometry& m) {
    try {
      const Pose pose = body_pose(m, true);
      vehicle_.p = pose.translation();
      vehicle_.R = pose.linear();
      const auto& v = m.twist.twist.linear;  // world frame, as px4ctrl reads it
      vehicle_.v << v.x, v.y, v.z;
      odom_time_ = control_time::Time::now();
    } catch (const std::exception& e) {
      ROS_ERROR_THROTTLE(1.0, "[approach] %s", e.what());
    }
  }
  void sighting(const LineSighting& m) {
    Sighting s;
    // Carry the measured age over to the steady clock that drives the controller.
    s.stamp = control_time::Time::now().toSec() - (ros::Time::now() - m.header.stamp).toSec();
    s.confirmed = m.confirmed;
    s.inconsistent = m.inconsistent;
    s.corridor_clear = m.corridor_clear;
    s.foot << m.foot.x, m.foot.y, m.foot.z;
    s.yaw = m.yaw;
    pending_ = s;
    sighting_time_ = control_time::Time::now();
  }
  void sent(const PositionCommand& m) {
    sent_ = from_msg(m);
    sent_time_ = control_time::Time::now();
  }

  bool on_start(Request&, Response& res) {
    const auto now = control_time::Time::now();
    if (phase_ != Phase::idle) return reply(res, false, "already running");
    if (!recent(odom_time_, now, 0.2)) return reply(res, false, "no odometry");
    if (!pilot_.rc_ok(now)) return reply(res, false, "no RC link");
    if (pilot_.takeover(now)) return reply(res, false, "vehicle is not under automatic control");
    if (!recent(sighting_time_, now, 1.0)) return reply(res, false, "line detector is silent");
    if (!cmd_pub_.getNumSubscribers()) return reply(res, false, "command switch is not connected");
    start_request_ = true;
    return reply(res, true, "searching");
  }
  bool on_finish(Request&, Response& res) {
    if (phase_ != Phase::hover) return reply(res, false, "not hovering at the wire");
    finish_request_ = true;
    return reply(res, true, "retreating");
  }
  bool on_abort(Request&, Response& res) {
    if (phase_ == Phase::idle) return reply(res, false, "not running");
    abort_request_ = true;
    return reply(res, true, "retreating");
  }

  void tick(const control_time::Event&) {
    const auto now = control_time::Time::now();
    ApproachInput in;
    in.stamp = now.toSec();
    in.odometry_ok = recent(odom_time_, now, 0.2);
    in.vehicle = vehicle_;
    in.start = start_request_;
    in.finish = finish_request_;
    // Without an RC link the pilot cannot intervene, so leave the wire.
    in.abort = abort_request_ || !pilot_.rc_ok(now);
    // px4ctrl needs a moment to accept the first setpoints. After that it must follow them.
    const bool settled = phase_ != Phase::idle && in.stamp - started_ > 1.0;
    in.takeover = pilot_.takeover(now) || (settled && !pilot_.following_commands());
    if (start_request_) {
      if (recent(sent_time_, now, 0.1)) {
        in.reference = sent_;
      } else {
        in.reference.p = vehicle_.p;  // px4ctrl is holding position by itself
        in.reference.yaw = std::atan2(vehicle_.R(1, 0), vehicle_.R(0, 0));
      }
      // traj_server stores a heading in yaw_dot. The command switch blends the heading instead.
      in.reference.yaw_rate = 0;
      in.reference.a.setZero();
      started_ = in.stamp;
      reset_pub_.publish(std_msgs::Empty());
    }
    in.sighting = pending_;
    pending_.reset();
    const auto out = control_.update(in);
    if (start_request_ && !out.active) ROS_WARN("[approach] start refused by the controller");
    start_request_ = false;
    if (out.active) cmd_pub_.publish(to_msg(out.setpoint, 0));
    const bool changed = out.phase != phase_;
    if (changed) {
      ROS_INFO("[approach] %s -> %s (%s)", name(phase_), name(out.phase), name(out.reason));
      phase_ = out.phase;
      entered_ = in.stamp;
      finish_request_ = abort_request_ = false;
    }
    if (changed || ++ticks_ % 5 == 0) {
      ApproachStatus s;
      s.header.stamp = ros::Time::now();
      s.header.frame_id = "world";
      s.phase = name(out.phase);
      s.reason = name(out.reason);
      s.active = out.active;
      s.limited = out.limited;
      s.gap = out.gap;
      s.lateral = out.lateral;
      s.yaw_error = out.yaw_error;
      status_pub_.publish(s);
    }
    // Hold briefly at the retreat point, then fall silent: planner or px4ctrl hover takes over.
    if (phase_ == Phase::done && in.stamp - entered_ > 0.5) control_.release();
  }

  ros::NodeHandle nh_;
  Approach control_;
  Pilot pilot_;
  Vehicle vehicle_;
  Setpoint sent_;
  std::optional<Sighting> pending_;
  control_time::Time odom_time_, sighting_time_, sent_time_;
  Phase phase_ = Phase::idle;
  double started_ = 0, entered_ = 0;
  bool start_request_ = false, finish_request_ = false, abort_request_ = false;
  unsigned ticks_ = 0;
  ros::Publisher cmd_pub_, status_pub_, reset_pub_;
  ros::Subscriber odom_sub_, sighting_sub_, sent_sub_;
  ros::ServiceServer start_, finish_, abort_;
  control_time::Timer timer_;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "approach");
  try {
    Node node{ros::NodeHandle("~")};
    ros::spin();
  } catch (const std::exception& e) {
    ROS_FATAL("[approach] %s", e.what());
    return 1;
  }
}
