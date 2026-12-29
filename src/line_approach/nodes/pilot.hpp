#pragma once

#include "control_time.hpp"
#include <mavros_msgs/RCIn.h>
#include <mavros_msgs/State.h>
#include <quadrotor_msgs/Px4ctrlState.h>
#include <ros/ros.h>

// Who has the vehicle, using the same switches and thresholds as px4ctrl.
// Ages use the steady clock: a system clock step must neither hide nor fake a timeout.
class Pilot {
 public:
  explicit Pilot(ros::NodeHandle& nh) {
    const auto hints = ros::TransportHints().tcpNoDelay();
    rc_sub_ = nh.subscribe("/mavros/rc/in", 10, &Pilot::rc, this, hints);
    fcu_sub_ = nh.subscribe("/mavros/state", 10, &Pilot::fcu, this, hints);
    ctrl_sub_ = nh.subscribe("/px4ctrl/state", 10, &Pilot::ctrl, this, hints);
  }

  bool rc_ok(const control_time::Time& now) const { return fresh(rc_time_, now); }

  // The pilot moved a switch, or px4ctrl or PX4 already left automatic control.
  bool takeover(const control_time::Time& now) const {
    return (!rc_time_.isZero() && !switches_) || !offboard_ ||
           !fresh(ctrl_time_, now) ||
           (ctrl_ != quadrotor_msgs::Px4ctrlState::CMD_CTRL &&
            ctrl_ != quadrotor_msgs::Px4ctrlState::AUTO_HOVER);
  }
  bool following_commands() const { return ctrl_ == quadrotor_msgs::Px4ctrlState::CMD_CTRL; }

 private:
  static bool fresh(const control_time::Time& t, const control_time::Time& now) {
    return !t.isZero() && (now - t).toSec() < 0.5;
  }
  void rc(const mavros_msgs::RCIn& m) {
    if (m.channels.size() < 6) return;
    // px4ctrl: channel 5 enables automatic control, channel 6 enables commands (both > 0.75).
    switches_ = m.channels[4] > 1750 && m.channels[5] > 1750;
    rc_time_ = control_time::Time::now();
  }
  void fcu(const mavros_msgs::State& m) { offboard_ = m.connected && m.mode == "OFFBOARD"; }
  void ctrl(const quadrotor_msgs::Px4ctrlState& m) {
    ctrl_ = m.state;
    ctrl_time_ = control_time::Time::now();
  }

  ros::Subscriber rc_sub_, fcu_sub_, ctrl_sub_;
  control_time::Time rc_time_, ctrl_time_;
  bool switches_ = false, offboard_ = false;
  int ctrl_ = 0;
};
