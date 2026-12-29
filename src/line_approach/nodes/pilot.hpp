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

  using Now = line_approach::timing::Now;
  using Ns = line_approach::timing::Ns;
  static constexpr Ns timeout = 500 * line_approach::timing::ms;
  static constexpr Ns fcu_timeout = 5 * timeout;
  bool rc_ok(Now now) const { return rc_time_.fresh(now, timeout); }

  // Preserve even a brief manual switch between two control ticks.
  bool takeover(Now now) {
    check_epoch(now);
    const bool moved = moved_;
    moved_ = false;
    return moved || (rc_time_.stamp() && !switches_) || !offboard_ ||
           !fcu_time_.fresh(now, fcu_timeout) || !ctrl_time_.fresh(now, timeout) || !automatic();
  }
  bool following_commands() const { return ctrl_ == quadrotor_msgs::Px4ctrlState::CMD_CTRL; }

 private:
  void check_epoch(Now now) {
    if (!epoch_.changed(now)) return;
    rc_time_ = ctrl_time_ = fcu_time_ = {};
    switches_ = offboard_ = false;
    moved_ = true;
  }
  bool automatic() const {
    return following_commands() || ctrl_ == quadrotor_msgs::Px4ctrlState::AUTO_HOVER;
  }
  void rc(const mavros_msgs::RCIn& m) {
    const auto now = control_time::now();
    check_epoch(now);
    if (m.channels.size() < 6) return;
    const bool enabled = m.channels[4] > 1750 && m.channels[5] > 1750;
    // Even a second switch sample in one clock tick may take control away.
    moved_ |= !enabled;
    if (rc_time_.accept(m.header.stamp.toNSec(), now, timeout) || !enabled) switches_ = enabled;
  }
  void fcu(const mavros_msgs::State& m) {
    const auto now = control_time::now();
    check_epoch(now);
    const bool enabled = m.connected && m.mode == "OFFBOARD";
    moved_ |= !enabled;
    if (fcu_time_.accept(m.header.stamp.toNSec(), now, fcu_timeout) || !enabled) offboard_ = enabled;
  }
  void ctrl(const quadrotor_msgs::Px4ctrlState& m) {
    const auto now = control_time::now();
    check_epoch(now);
    const bool enabled = m.state == quadrotor_msgs::Px4ctrlState::CMD_CTRL ||
                         m.state == quadrotor_msgs::Px4ctrlState::AUTO_HOVER;
    if (!ctrl_time_.accept(m.header.stamp.toNSec(), now, timeout) && enabled) return;
    ctrl_ = m.state;
    moved_ |= !automatic();
  }

  ros::Subscriber rc_sub_, fcu_sub_, ctrl_sub_;
  line_approach::timing::Epoch epoch_;
  line_approach::timing::Stream rc_time_, ctrl_time_, fcu_time_;
  bool moved_ = false, switches_ = false, offboard_ = false;
  int ctrl_ = 0;
};
