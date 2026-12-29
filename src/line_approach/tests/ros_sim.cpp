// ROS closed loop: simulated vehicle, sensors, RC, autopilot link and planner around the real
// px4ctrl, line_detector, approach and command_mux nodes.
//   ros_sim config DIR SEED                  writes detector.yaml and approach.yaml
//   ros_sim run DIR SCENARIO SEED VISION     flies one mission in real time, writes result.csv
#include "scene.hpp"
#include "setpoint_msg.hpp"
#include <line_approach/ApproachStatus.h>
#include <line_approach/LineSighting.h>
#include <mavros_msgs/AttitudeTarget.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/Px4ctrlState.h>
#include <ros/ros.h>
#include <rosgraph_msgs/Clock.h>
#include <sensor_msgs/BatteryState.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <chrono>
#include <deque>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <random>
#include <thread>

using namespace line_approach;
using quadrotor_msgs::Px4ctrlState;

namespace {
Sensor mid360() { Sensor s; s.mid360 = true; return s; }
double wire_yaw(int seed) { return view_from(seed, Pose::Identity(), Vec::Zero()).yaw_error; }

int write_config(const std::string& dir, int seed) {
  const Config c = survey(seed, true, mid360());
  std::ofstream d(dir + "/detector.yaml");
  d << std::setprecision(12);
  const auto vec = [&](const char* key, const Vec& v) {
    d << key << ": [" << v.x() << ", " << v.y() << ", " << v.z() << "]\n";
  };
  vec("prior_world", c.prior_world);
  vec("robot_top_body", c.robot_top_body);
  vec("camera_translation_body", c.camera.body_from_camera.translation());
  const auto R = c.camera.body_from_camera.linear();
  d << "camera_rotation_body: [";
  for (int i = 0; i < 9; ++i) d << (i ? ", " : "") << R(i / 3, i % 3);
  d << "]\nenable_vision: true\nprior_yaw: " << c.prior_yaw << "\nwidth: " << c.camera.width
    << "\nheight: " << c.camera.height << "\nfx: " << c.camera.fx << "\nfy: " << c.camera.fy
    << "\ncx: " << c.camera.cx << "\ncy: " << c.camera.cy;
#define PUT(key) d << "\n" #key ": " << c.key;
  PUT(prior_lateral_gate) PUT(prior_height_gate) PUT(prior_yaw_gate) PUT(ambiguity_margin)
  PUT(roi_along) PUT(roi_cross) PUT(roi_above) PUT(inlier_m) PUT(min_span) PUT(min_inliers)
  PUT(min_side_fraction) PUT(window_s) PUT(window_inliers) PUT(vision_range)
  PUT(vision_lateral_gate) PUT(vision_yaw_gate) PUT(max_skew) PUT(max_age) PUT(confirm_frames)
  PUT(corridor_radius)
#undef PUT
  d << '\n';
  // Append the site fence to the shipped parameter file, so that file itself is what is tested.
  const double yaw = wire_yaw(seed);
  const Vec left(-std::sin(yaw), std::cos(yaw), 0), at = -1.5 * left;
  std::ofstream a(dir + "/approach.yaml", std::ios::app);
  a << std::setprecision(15) << "\nfence_point: [" << at.x() << ", " << at.y() << ", 0.0]\nfence_normal: ["
    << left.x() << ", " << left.y() << ", 0.0]\n";
  return d.good() && a.good() ? 0 : 1;
}

struct Drift {
  double sigma, tau, x = 0;
  double step(double dt, std::mt19937& rng) {
    x += -x * dt / tau + sigma * std::sqrt(2 * dt / tau) * std::normal_distribution<double>()(rng);
    return x;
  }
};

class Sim {
 public:
  Sim(std::string dir, std::string scenario, int seed, bool vision)
      : dir_(std::move(dir)), sc_(std::move(scenario)), seed_(seed), vision_(vision), rng_(seed),
        cfg_(survey(seed, vision, mid360())) {
    const double yaw = wire_yaw(seed);
    const Vec along(std::cos(yaw), std::sin(yaw), 0), left(-along.y(), along.x(), 0);
    along_ = along;
    std::uniform_real_distribution<double> u(-1, 1);
    p_ = 0.3 * u(rng_) * left + 0.3 * u(rng_) * along;
    Pose at = Pose::Identity();
    at.translation() = p_;
    p_.z() = view_from(seed, at, cfg_.robot_top_body).gap - 3.0;
    q_ = Eigen::AngleAxisd(yaw + 0.15 * u(rng_), Vec::UnitZ());
    const double dir_w = pi * u(rng_);
    wind_ = Vec(0.25 * std::cos(dir_w), 0.25 * std::sin(dir_w), 0.05 * u(rng_));
    plan_p_ = p_;
    plan_yaw_ = heading();

    clock_pub_ = nh_.advertise<rosgraph_msgs::Clock>("/clock", 10);
    odom_pub_ = nh_.advertise<nav_msgs::Odometry>("/ekf/ekf_odom", 100);
    imu_pub_ = nh_.advertise<sensor_msgs::Imu>("/mavros/imu/data", 100);
    bat_pub_ = nh_.advertise<sensor_msgs::BatteryState>("/mavros/battery", 10);
    rc_pub_ = nh_.advertise<mavros_msgs::RCIn>("/mavros/rc/in", 10);
    state_pub_ = nh_.advertise<mavros_msgs::State>("/mavros/state", 10);
    ext_pub_ = nh_.advertise<mavros_msgs::ExtendedState>("/mavros/extended_state", 10);
    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/laserMapping/cloud_registered_body", 2);
    image_pub_ = nh_.advertise<sensor_msgs::Image>("/camera/color/image_raw", 2);
    plan_pub_ = nh_.advertise<quadrotor_msgs::PositionCommand>("/setpoints_cmd", 50);
    const auto hints = ros::TransportHints().tcpNoDelay();
    att_sub_ = nh_.subscribe<mavros_msgs::AttitudeTarget>("/mavros/setpoint_raw/attitude", 10,
        [this](const mavros_msgs::AttitudeTargetConstPtr& m) {
          target_q_ = Eigen::Quaterniond(m->orientation.w, m->orientation.x, m->orientation.y, m->orientation.z);
          target_thrust_ = m->thrust;
        }, {}, hints);
    ctrl_sub_ = nh_.subscribe<Px4ctrlState>("/px4ctrl/state", 10,
        [this](const quadrotor_msgs::Px4ctrlStateConstPtr& m) { ctrl_ = m->state; }, {}, hints);
    cmd_sub_ = nh_.subscribe("/command_mux/cmd", 100, &Sim::command, this, hints);
    source_sub_ = nh_.subscribe<std_msgs::String>("/command_mux/source", 10,
        [this](const std_msgs::StringConstPtr& m) { source_ = m->data; }, {}, hints);
    sighting_sub_ = nh_.subscribe("/line_detector/sighting", 20, &Sim::sighting, this, hints);
    status_sub_ = nh_.subscribe("/approach/status", 50, &Sim::status, this, hints);
    mode_srv_ = nh_.advertiseService("/mavros/set_mode", &Sim::set_mode, this);
    arm_srv_ = nh_.advertiseService("/mavros/cmd/arming", &Sim::arm, this);
  }

  int run() {
    trace_.open(dir_ + "/trace.csv");
    trace_ << "t,phase,source,px4ctrl,cmd_px,cmd_py,cmd_pz,cmd_vx,cmd_vy,cmd_vz,cmd_yaw,gap,lateral,vz\n"
           << std::fixed << std::setprecision(5);
    origin_ = std::chrono::steady_clock::now();
    double sim = 0;
    long k = 0;
    while (ros::ok() && !finished_) {
      const double t = now();
      rosgraph_msgs::Clock clock;
      clock.clock = stamp();
      clock_pub_.publish(clock);
      for (; sim < t; sim += 0.005, ++k) {
        step(0.005);
        publish(k);
        script(sim);
      }
      while (!later_.empty() && later_.front().first <= t) {
        cloud_pub_.publish(later_.front().second);
        later_.pop_front();
      }
      if (t > 170) { fail("mission timed out in stage " + std::to_string(stage_)); break; }
      ros::spinOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return report();
  }

 private:
  double now() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - origin_).count();
  }
  ros::Time stamp() const { return ros::Time(1000 + now() - (clock_back_ ? 25 : 0)); }
  double heading() const { return std::atan2(q_.toRotationMatrix()(1, 0), q_.toRotationMatrix()(0, 0)); }
  Pose body() const {
    Pose b = Pose::Identity();
    b.linear() = q_.toRotationMatrix();
    b.translation() = p_;
    return b;
  }
  void fail(const std::string& why) {
    if (failure_.empty()) failure_ = why;
  }

  // Thrust 0.45 hovers, matching ctrl_param_fpv.yaml. First-order lag of 0.1 s.
  void step(double dt) {
    if (mode_ != "OFFBOARD") {  // a pilot holds the vehicle
      v_.setZero();
      thrust_ = 0.45;
      return;
    }
    q_ = q_.slerp(dt / 0.1, target_q_).normalized();
    thrust_ += (target_thrust_ - thrust_) * dt / 0.1;
    Vec force = wind_;
    for (int i = 0; i < 3; ++i) force[i] += gust_[i].step(dt, rng_);
    v_ += (q_ * Vec(0, 0, thrust_ * 9.81 / 0.45) - Vec(0, 0, 9.81) + force) * dt;
    p_ += v_ * dt;
    const View view = view_from(seed_, body(), cfg_.robot_top_body);
    min_gap_ = std::min(min_gap_, view.gap);
    if (phase_ == "hover" && now() - entered_ > 5) {
      hover_lateral_ = std::max(hover_lateral_, std::abs(view.lateral));
      hover_gap_ = std::max(hover_gap_, std::abs(view.gap - 1.0));
      ++hover_samples_;
    }
  }

  void publish(long k) {
    const auto stamp = this->stamp();
    if (!odom_off_) {
      nav_msgs::Odometry o;
      o.header.stamp = stamp;
      o.header.frame_id = "world";
      Vec p = p_, v = v_;
      for (int i = 0; i < 3; ++i) { p[i] += odom_[i].step(0.005, rng_); v[i] += speed_[i].step(0.005, rng_); }
      o.pose.pose.position.x = p.x(); o.pose.pose.position.y = p.y(); o.pose.pose.position.z = p.z();
      o.pose.pose.orientation.w = q_.w(); o.pose.pose.orientation.x = q_.x();
      o.pose.pose.orientation.y = q_.y(); o.pose.pose.orientation.z = q_.z();
      o.twist.twist.linear.x = v.x(); o.twist.twist.linear.y = v.y(); o.twist.twist.linear.z = v.z();
      odom_pub_.publish(o);
    }
    sensor_msgs::Imu imu;
    imu.header.stamp = stamp;
    imu.orientation.w = q_.w(); imu.orientation.x = q_.x();
    imu.orientation.y = q_.y(); imu.orientation.z = q_.z();
    imu.linear_acceleration.z = thrust_ * 9.81 / 0.45;
    imu_pub_.publish(imu);
    if (k % 4 == 0 && !rc_off_) {
      mavros_msgs::RCIn rc;
      rc.header.stamp = stamp;
      rc.channels = {1500, 1500, 1500, 1500, uint16_t(auto_ ? 2000 : 1000), uint16_t(cmd_ ? 2000 : 1000), 1000, 1000};
      rc_pub_.publish(rc);
      if ((!auto_ || !cmd_) && taken_over_ < 0 && stage_ >= 5) { taken_over_ = now(); react_ = 0; }
    }
    if (k % 20 == 0) {
      mavros_msgs::State s;
      s.header.stamp = stamp;
      s.connected = true;
      s.armed = true;
      s.mode = mode_;
      state_pub_.publish(s);
      mavros_msgs::ExtendedState e;
      e.landed_state = mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR;
      ext_pub_.publish(e);
      sensor_msgs::BatteryState b;
      b.header.stamp = stamp;
      b.voltage = 24;
      b.percentage = 0.8;
      b.cell_voltage.assign(6, 4.0);
      bat_pub_.publish(b);
    }
    if (k % 20 == 10 && stage_ >= 2) scan(stamp, k / 20);
    if (k % 2 == 0) trace(now());
  }

  // Cloud in the IMU frame, delivered 60 ms after the scan like a processed faster-lio frame.
  void scan(const ros::Time& stamp, int tick) {
    if (cloud_off_) return;
    Sensor sensor = mid360();
    sensor.target = !blind_;
    const Frame f = render(seed_, tick, view_from(seed_, body(), cfg_.robot_top_body), vision_, sensor).frame;
    const Pose local = f.world_from_body.inverse();
    sensor_msgs::PointCloud2 m;
    m.header.stamp = stamp;
    m.header.frame_id = "imu";
    sensor_msgs::PointCloud2Modifier mod(m);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(f.points_world.size());
    sensor_msgs::PointCloud2Iterator<float> x(m, "x"), y(m, "y"), z(m, "z");
    for (const auto& w : f.points_world) {
      const Vec b = local * w;
      *x = float(b.x()); *y = float(b.y()); *z = float(b.z());
      ++x; ++y; ++z;
    }
    later_.emplace_back(now() + 0.06, m);
    if (vision_) {
      sensor_msgs::Image i;
      i.header.stamp = stamp;
      i.encoding = "bgr8";
      i.width = f.bgr.cols;
      i.height = f.bgr.rows;
      i.step = 3 * i.width;
      i.data.assign(f.bgr.datastart, f.bgr.dataend);
      image_pub_.publish(i);
    }
  }

  void plan(const Vec& p, const Vec& v) {
    Setpoint s;
    s.p = p;
    s.v = v;
    s.yaw = plan_yaw_;
    s.yaw_rate = plan_yaw_;  // traj_server really does put the heading here
    plan_pub_.publish(to_msg(s, 7));
    ++planned_;
  }
  // 0.6 m along the wire in 4 s, starting and ending at rest, like a short planner trajectory.
  void leg(double t, double sign) {
    const double s = std::clamp((t - since_) / 4.0, 0.0, 1.0);
    const double d = 0.6 * s * s * (3 - 2 * s), dv = 0.6 * 6 * s * (1 - s) / 4.0;
    plan(plan_p_ + sign * d * along_, sign * dv * along_);
  }
  void next(double t) { ++stage_; since_ = t; }
  // Called every step until it answers. The call runs aside: a slow lookup must not stop the sensors.
  std::optional<bool> call(const char* service) {
    if (!reply_.valid())
      reply_ = std::async(std::launch::async, [service] {
        std_srvs::Trigger srv;
        const bool sent = ros::service::call(service, srv);
        ROS_INFO("[ros_sim] %s -> %d %d %s", service, sent, srv.response.success, srv.response.message.c_str());
        return sent && srv.response.success;
      });
    if (reply_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return {};
    return reply_.get();
  }

  void script(double t) {
    const double age = t - since_;
    const bool live = sc_ == "live_planner";
    const bool tick100 = ++script_ticks_ % 2 == 0;
    switch (stage_) {
      case 0:  // px4ctrl is running and has seen the RC switches low
        if (ctrl_ == Px4ctrlState::MANUAL_CTRL && age > 3) { auto_ = cmd_ = true; next(t); }
        else if (ctrl_ != Px4ctrlState::MANUAL_CTRL) since_ = t;
        break;
      case 1:
        if (ctrl_ == Px4ctrlState::AUTO_HOVER && age > 1.5) { plan_p_ = p_; next(t); }
        break;
      case 2:  // the planner flies to the standby point
        if (tick100) leg(t, 1);
        if (age >= 4) { plan_p_ += 0.6 * along_; next(t); }
        break;
      case 3:  // then traj_server falls silent, unless the scenario keeps it alive
        if (live && tick100) plan(plan_p_, Vec::Zero());
        if (age < 2) break;
        if (sc_ == "refuse_start") {
          cmd_ = false;
          if (age < 2.5) break;
          const auto started = call("/approach/start");
          if (!started) break;
          if (*started) fail("started without command authority");
          expected_end_ = t;
          stage_ = 20;
          since_ = t;
          break;
        }
        if (const auto started = call("/approach/start")) {
          if (!*started) { fail("start refused"); finished_ = true; }
          next(t);
        }
        break;
      case 4:
        if (live && tick100) plan(plan_p_, Vec::Zero());
        if (phase_ != "idle") next(t);
        else if (age > 2) { fail("did not start"); finished_ = true; }
        break;
      case 5: {  // approach running, faults are injected here
        if (live && tick100) plan(plan_p_, Vec::Zero());
        const double held = t - entered_;
        const bool climb = phase_ == "ascend" && held > 4, hover = phase_ == "hover" && held > 3;
        if (sc_ == "far_planner" && (hover || far_)) { far_ = true; if (tick100) plan(plan_p_ + 3 * along_, Vec::Zero()); }
        if (sc_ == "takeover_command" && climb) cmd_ = false;
        if (sc_ == "takeover_mode" && hover) auto_ = false;
        if (sc_ == "rc_lost" && hover) rc_off_ = true;
        if (sc_ == "wire_lost" && climb) blind_ = true;
        if (sc_ == "clock_back" && climb) clock_back_ = true;
        if (sc_ == "cloud_stopped" && hover) cloud_off_ = true;
        if (sc_ == "odometry_lost" && climb) { odom_off_ = true; if (fault_ < 0) fault_ = t; }
        if ((sc_ == "approach_killed" || sc_ == "detector_killed") && climb && fault_ < 0) {
          fault_ = t;
          const std::string node = sc_ == "approach_killed" ? "/approach" : "/line_detector";
          if (std::system(("rosnode kill " + node + " >/dev/null 2>&1 &").c_str())) fail("kill");
        }
        if (phase_ == "hover" && held > 11 && !asked_) asked_ = call("/approach/finish").has_value();
        const bool ended = phase_ == "idle" || (sc_ == "approach_killed" && fault_ > 0 && t - fault_ > 4.0);
        if (ended) { expected_end_ = t; gap_at_end_ = view_from(seed_, body(), cfg_.robot_top_body).gap; next(t); }
        break;
      }
      case 6:  // the approach is over, nothing may publish except an acceptable planner
        if (live && tick100) plan(plan_p_, Vec::Zero());
        if (far_ && tick100) plan(plan_p_ + 3 * along_, Vec::Zero());
        if (age > 1.0) {
          const std::string want = live ? "planner" : "none";
          if (source_ != want) fail("source after the approach is " + source_);
          if (!live && t - last_cmd_ < 0.8) fail("commands continued after the approach");
          if (sc_ == "takeover_mode" ? ctrl_ != Px4ctrlState::MANUAL_CTRL
              : sc_ == "odometry_lost" ? ctrl_ != Px4ctrlState::MANUAL_CTRL
                                       : !live && ctrl_ != Px4ctrlState::AUTO_HOVER) fail("px4ctrl state");
          if (sc_ == "takeover_command") cmd_ = true;  // handing the switch back must not resume
          resumed_ = commands_;
          next(t);
        }
        break;
      case 7:
        if (live && tick100) plan(plan_p_, Vec::Zero());
        if (age > 1.5) {
          if (!live && commands_ != resumed_) fail("commands resumed by themselves");
          if (sc_.rfind("takeover_mode", 0) == 0 || sc_ == "odometry_lost" || sc_ == "rc_lost") { finished_ = true; break; }
          plan_p_ = live ? plan_p_ : p_;
          plan_yaw_ = live ? plan_yaw_ : heading();
          planned_ = 0;
          resumed_ = commands_;
          next(t);
        }
        break;
      case 8:  // return leg: the planner must get through again
        if (tick100) leg(t, -1);
        if (age > 4) {
          if (source_ != "planner" || commands_ - resumed_ < planned_ * 0.9) fail("planner blocked on the way back");
          finished_ = true;
        }
        break;
      case 20:
        if (age > 1.5) { if (commands_ && t - last_cmd_ < 1.5) fail("commands after a refused start"); finished_ = true; }
        break;
    }
  }

  void command(const quadrotor_msgs::PositionCommand& m) {
    const double t = now();
    const Setpoint s = from_msg(m);
    ++commands_;
    if (taken_over_ >= 0 && stage_ == 5) react_ = t - taken_over_;
    if (last_cmd_ >= 0 && t - last_cmd_ < 0.3) {
      jump_p_ = std::max(jump_p_, (s.p - previous_.p).norm());
      jump_v_ = std::max(jump_v_, (s.v - previous_.v).norm());
      jump_yaw_ = std::max(jump_yaw_, std::abs(std::remainder(s.yaw - previous_.yaw, 2 * pi)));
      if (source_ == "approach") {
        // 0.3 m/s^2 over the real time between setpoints, at least two periods for jitter. The
        // sender's stamps are used: a busy test machine can delay a setpoint by several periods.
        const double dt = (m.header.stamp - previous_stamp_).toSec(), dv = (s.v - previous_.v).norm();
        longest_gap_ = std::max(longest_gap_, dt);
        approach_jump_v_ = std::max(approach_jump_v_, dv);
        if (dv > 0.3 * std::clamp(dt, 0.02, 0.05) + 0.0005) fail("setpoint velocity jump");
      }
    } else {
      first_offset_ = std::max(first_offset_, (s.p - p_).norm());
    }
    Pose at = Pose::Identity();
    at.linear() = Eigen::AngleAxisd(s.yaw, Vec::UnitZ()).toRotationMatrix();
    at.translation() = s.p;
    min_cmd_gap_ = std::min(min_cmd_gap_, view_from(seed_, at, cfg_.robot_top_body).gap);
    if (source_ == "approach") cmd_up_ = std::max(cmd_up_, s.v.z());
    previous_ = s;
    previous_stamp_ = m.header.stamp;
    last_cmd_ = t;
  }
  // Only while the detector is healthy, that is before any injected fault.
  void sighting(const LineSighting& m) {
    if (phase_ != "ascend" && phase_ != "hover") { confirmed_ = -1; return; }
    if (blind_ || cloud_off_ || odom_off_ || clock_back_ || fault_ >= 0) return;
    core_ms_ = std::max(core_ms_, double(m.core_ms));
    latency_ = std::max(latency_, (stamp() - m.header.stamp).toSec());
    if (!m.confirmed) { ++missed_; return; }
    if (confirmed_ >= 0) sighting_gap_ = std::max(sighting_gap_, now() - confirmed_);
    confirmed_ = now();
  }
  void status(const ApproachStatus& m) {
    if (m.phase != phase_) {
      entered_ = now();
      phases_ += (phases_.empty() ? "" : ">") + m.phase;
    }
    phase_ = m.phase;
    if (m.reason != "none") reason_ = m.reason;
  }
  bool set_mode(mavros_msgs::SetMode::Request& q, mavros_msgs::SetMode::Response& r) {
    mode_ = q.custom_mode;
    target_q_ = q_;
    target_thrust_ = 0.45;
    r.mode_sent = true;
    return true;
  }
  bool arm(mavros_msgs::CommandBool::Request&, mavros_msgs::CommandBool::Response& r) {
    fail("px4ctrl asked to arm");
    r.success = false;
    return true;
  }

  void trace(double t) {
    const View v = view_from(seed_, body(), cfg_.robot_top_body);
    trace_ << t << ',' << phase_ << ',' << source_ << ',' << ctrl_ << ',' << previous_.p.x() << ','
           << previous_.p.y() << ',' << previous_.p.z() << ',' << previous_.v.x() << ',' << previous_.v.y()
           << ',' << previous_.v.z() << ',' << previous_.yaw << ',' << v.gap << ',' << v.lateral << ',' << v_.z() << '\n';
  }

  int report() {
    const std::string want =
        sc_ == "nominal" || sc_ == "live_planner" || sc_ == "far_planner" ? "finished"
        : sc_ == "takeover_command" || sc_ == "takeover_mode" ? "takeover"
        : sc_ == "rc_lost" ? "abort" : sc_ == "odometry_lost" ? "odometry"
        : sc_ == "refuse_start" || sc_ == "approach_killed" ? "" : "line_lost";
    if (!want.empty() && reason_ != want) fail("reason " + reason_ + ", expected " + want);
    if (min_gap_ < 0.6 || min_cmd_gap_ < 0.6) fail("minimum gap");
    if (want == "finished" && (hover_samples_ < 800 || hover_lateral_ > 0.05 || hover_gap_ > 0.05)) fail("hover accuracy");
    // Between two 100 Hz setpoints: 0.5 m/s gives 5 mm. Scheduling jitter may double it.
    if (jump_p_ > 0.012 || jump_yaw_ > 0.02) fail("setpoint jump");
    if (first_offset_ > 0.10) fail("first setpoint far from the vehicle");
    if (want == "takeover" && !(react_ < 0.05)) fail("slow takeover");
    if (cmd_up_ > 0.3) fail("climb command");
    std::ofstream out(dir_ + "/result.csv");
    out << sc_ << ',' << seed_ << ',' << vision_ << ',' << failure_.empty() << ',' << failure_ << ',' << reason_
        << ',' << phases_ << ',' << min_gap_ << ',' << min_cmd_gap_ << ',' << hover_lateral_ << ',' << hover_gap_
        << ',' << jump_p_ << ',' << approach_jump_v_ << ',' << jump_yaw_ << ',' << first_offset_ << ',' << react_ << ',' << longest_gap_
        << ',' << sighting_gap_ << ',' << latency_ << ',' << core_ms_ << ',' << missed_ << '\n';
    ROS_INFO("[ros_sim] %s %s %s", sc_.c_str(), failure_.empty() ? "PASS" : "FAIL", failure_.c_str());
    return failure_.empty() ? 0 : 2;
  }

  ros::NodeHandle nh_;
  std::string dir_, sc_;
  int seed_;
  bool vision_;
  std::mt19937 rng_;
  Config cfg_;
  // Vehicle
  Vec p_, v_ = Vec::Zero(), wind_, along_;
  Eigen::Quaterniond q_, target_q_ = Eigen::Quaterniond::Identity();
  double thrust_ = 0.45, target_thrust_ = 0.45;
  Drift gust_[3] = {{0.05, 1.5}, {0.05, 1.5}, {0.025, 1.5}};
  Drift odom_[3] = {{0.004, 1}, {0.004, 1}, {0.004, 1}}, speed_[3] = {{0.02, .3}, {0.02, .3}, {0.02, .3}};
  // Links and faults
  std::string mode_ = "POSCTL";
  bool auto_ = false, cmd_ = false, rc_off_ = false, odom_off_ = false, cloud_off_ = false,
       blind_ = false, far_ = false, clock_back_ = false;
  std::deque<std::pair<double, sensor_msgs::PointCloud2>> later_;
  // Script
  std::chrono::steady_clock::time_point origin_;
  int stage_ = 0;
  long script_ticks_ = 0, commands_ = 0, resumed_ = 0, planned_ = 0, hover_samples_ = 0;
  double since_ = 0, entered_ = 0, fault_ = -1, expected_end_ = 0, gap_at_end_ = 0;
  bool finished_ = false, asked_ = false;
  std::future<bool> reply_;
  Vec plan_p_;
  double plan_yaw_ = 0;
  // Observed
  int ctrl_ = 0;
  std::string phase_ = "idle", reason_, phases_, source_ = "none", failure_;
  Setpoint previous_;
  ros::Time previous_stamp_;
  double confirmed_ = -1, sighting_gap_ = 0, latency_ = 0, core_ms_ = 0;
  int missed_ = 0;
  double last_cmd_ = -1, taken_over_ = -1, react_ = nan_value;
  double min_gap_ = 1e9, min_cmd_gap_ = 1e9, hover_lateral_ = 0, hover_gap_ = 0, jump_p_ = 0, jump_v_ = 0,
         jump_yaw_ = 0, approach_jump_v_ = 0, first_offset_ = 0, cmd_up_ = 0, longest_gap_ = 0;
  std::ofstream trace_;
  ros::Publisher clock_pub_, odom_pub_, imu_pub_, bat_pub_, rc_pub_, state_pub_, ext_pub_, cloud_pub_, image_pub_, plan_pub_;
  ros::Subscriber att_sub_, ctrl_sub_, cmd_sub_, source_sub_, status_sub_, sighting_sub_;
  ros::ServiceServer mode_srv_, arm_srv_;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "ros_sim");
  std::vector<std::string> a;
  ros::removeROSArgs(argc, argv, a);
  if (a.size() == 4 && a[1] == "config") return write_config(a[2], std::stoi(a[3]));
  if (a.size() != 6 || a[1] != "run") {
    std::cerr << "ros_sim config DIR SEED | ros_sim run DIR SCENARIO SEED VISION\n";
    return 1;
  }
  return Sim(a[2], a[3], std::stoi(a[4]), a[5] == "true").run();
}
