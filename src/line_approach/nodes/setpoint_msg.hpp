#pragma once

#include "line_approach/approach.hpp"
#include <quadrotor_msgs/PositionCommand.h>
#include <ros/ros.h>

inline line_approach::Setpoint from_msg(const quadrotor_msgs::PositionCommand& m) {
  line_approach::Setpoint s;
  s.p << m.position.x, m.position.y, m.position.z;
  s.v << m.velocity.x, m.velocity.y, m.velocity.z;
  s.a << m.acceleration.x, m.acceleration.y, m.acceleration.z;
  s.yaw = m.yaw;
  s.yaw_rate = m.yaw_dot;
  return s;
}

inline quadrotor_msgs::PositionCommand to_msg(const line_approach::Setpoint& s, uint32_t id) {
  quadrotor_msgs::PositionCommand m;
  m.header.stamp = ros::Time::now();
  m.header.frame_id = "world";
  m.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
  m.trajectory_id = id;
  m.position.x = s.p.x(); m.position.y = s.p.y(); m.position.z = s.p.z();
  m.velocity.x = s.v.x(); m.velocity.y = s.v.y(); m.velocity.z = s.v.z();
  m.acceleration.x = s.a.x(); m.acceleration.y = s.a.y(); m.acceleration.z = s.a.z();
  m.yaw = s.yaw;
  m.yaw_dot = s.yaw_rate;
  return m;
}
