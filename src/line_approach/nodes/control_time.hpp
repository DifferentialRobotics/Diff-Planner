#pragma once

#include "line_approach/timing.hpp"
#include <ros/ros.h>
#include <stdexcept>
#ifdef LINE_MISSION_SIM
#include <std_msgs/Time.h>
#endif

// Only the extra mission_* test executables follow /clock. Production watchdogs
// always use monotonic time, even when a ROS master sets /use_sim_time.
namespace control_time {
#ifdef LINE_MISSION_SIM
using Time = ros::Time;
using Timer = ros::Timer;
using Event = ros::TimerEvent;
inline Timer every_tick(ros::NodeHandle& nh, const ros::TimerCallback& cb) {
  if (!ros::Time::isSimTime()) throw std::logic_error("Mission tests require a simulated clock");
  // Acknowledge every callback, regardless of the detector result, active mode
  // or presence of a command. Only test targets publish these scheduling ticks.
  auto ack = nh.advertise<std_msgs::Time>("tick", 4);
  return nh.createTimer(ros::Duration(0.01), [ack, cb](const Event& event) {
    std_msgs::Time tick;
    tick.data = Time::now();
    cb(event);
    ack.publish(tick);
  });
}
#else
using Time = ros::SteadyTime;
using Timer = ros::SteadyTimer;
using Event = ros::SteadyTimerEvent;
inline Timer every_tick(ros::NodeHandle& nh, const ros::SteadyTimerCallback& cb) {
  return nh.createSteadyTimer(ros::WallDuration(0.01), cb);
}
#endif
inline line_approach::timing::Now now() {
  using line_approach::timing::Ns;
#ifdef LINE_MISSION_SIM
  const auto t = static_cast<Ns>(Time::now().toNSec());
  return {t, t};
#else
  return {static_cast<Ns>(ros::Time::now().toNSec()), static_cast<Ns>(Time::now().toNSec())};
#endif
}
}  // namespace control_time
