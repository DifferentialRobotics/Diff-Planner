#include "line_approach/command_switch.hpp"

#include <algorithm>
#include <cmath>

namespace line_approach {

const char* name(Source s) {
  constexpr const char* names[] = {"none", "planner", "approach"};
  return names[int(s)];
}

void CommandSwitch::interrupt() {
  silence();
  planner_gated_ = true;
  approach_blocked_ = false;
}

void CommandSwitch::silence() {
  source_ = Source::none;
  last_.reset();
  handover_.reset();
}

std::optional<Setpoint> CommandSwitch::publish(const Setpoint& target, double stamp) {
  Setpoint out = target;
  if (handover_) {
    out = handover_->step(target, std::clamp(stamp - last_stamp_, 0.0, 0.05));
    if (handover_->settled()) handover_.reset();
  }
  last_ = out;
  last_stamp_ = stamp;
  return out;
}

std::optional<Setpoint> CommandSwitch::update(const SwitchInput& in) {
  if (!in.approach) approach_blocked_ = false;
  if (in.takeover && (source_ == Source::approach || in.approach || planner_gated_)) {
    silence();
    approach_blocked_ = in.approach.has_value();
    planner_gated_ = true;
    return {};
  }

  if (in.approach && !approach_blocked_) {
    if (source_ != Source::approach) {
      handover_.reset();
      if (!in.vehicle || !((in.vehicle->p - in.approach->p).norm() <= max_offset)) {
        silence();
        approach_blocked_ = planner_gated_ = true;
        return {};
      }
      if (last_ && in.stamp >= last_stamp_ && in.stamp - last_stamp_ < 0.1) {
        if ((last_->p - in.approach->p).norm() > max_offset) {
          silence();
          approach_blocked_ = planner_gated_ = true;
          return {};
        }
        handover_.emplace(*last_, *in.approach);
      }
      source_ = Source::approach;
    }
    return publish(*in.approach, in.stamp);
  }

  const bool ended = source_ == Source::approach;
  if (ended) planner_gated_ = true;
  if (in.planner && planner_gated_) {
    if (ended && last_ && in.vehicle && (in.planner->p - in.vehicle->p).norm() <= max_offset &&
        (in.planner->p - last_->p).norm() <= max_offset) {
      handover_.emplace(*last_, *in.planner);
      planner_gated_ = false;
    } else if (!ended && in.vehicle && (in.planner->p - in.vehicle->p).norm() <= max_offset) {
      // px4ctrl was hovering here. traj_server restarts with its heading from before the approach.
      handover_.emplace(*in.vehicle, *in.planner);
      last_stamp_ = in.stamp;  // so the first setpoint is the vehicle pose itself
      planner_gated_ = false;
    }
  }
  if (!in.planner || planner_gated_) {
    silence();
    return {};
  }
  source_ = Source::planner;
  return publish(*in.planner, in.stamp);
}

void CommandRouter::revoke() {
  if (active_) blocked_ = active_;
  active_.reset();
  sw_.interrupt();
}

void CommandRouter::reset_clock() {
  revoke();
  planner_ = approach_ = {};
  last_output_ = 0;
}

std::optional<Setpoint> CommandRouter::handle(timing::Now now, bool manual,
    const std::optional<Setpoint>& pose, Source event, Ns stamp, const Setpoint& target,
    std::uint32_t session) {
  constexpr Ns timeout = 100 * timing::ms;
  // Expire BEFORE overwriting any timestamp, even when a callback beats the watchdog.
  if ((active_ && (manual || !approach_.fresh(now, timeout))) ||
      (source() == Source::planner &&
       (!planner_.fresh(now, timeout) || (manual && sw_.blending())))) revoke();
  if (event == Source::none) return {};
  if (!target.p.allFinite() || !target.v.allFinite() || !target.a.allFinite() ||
      !std::isfinite(target.yaw) || !std::isfinite(target.yaw_rate)) return {};
  SwitchInput in;
  in.vehicle = pose;
  in.takeover = manual;
  in.stamp = now.control * 1e-9;
  if (event == Source::approach) {
    // Serial-number arithmetic allows uint32 rollover, never an older interrupted run.
    if (!session || (blocked_ && (session == *blocked_ || session - *blocked_ >= 0x80000000u)) ||
        (active_ && active_ != session) || stamp < last_output_ ||
        !approach_.accept(stamp, now, timeout)) return {};
    if (manual) {
      revoke();
      blocked_ = session;
      return {};
    }
    active_ = session;
    // If the planner won this exact tick, reserve the next tick for the approach.
    // Publishing both with the same stamp would give the receiver a zero time step.
    if (stamp == last_output_) return {};
    in.approach = target;
  } else {
    if (active_ || stamp <= last_output_) return {};
    const double dt = (stamp - planner_.stamp()) * 1e-9;
    const bool consecutive = planner_.fresh(now, timeout);
    if (!planner_.accept(stamp, now, timeout)) return {};
    in.planner = target;
    // traj_server puts heading in yaw_dot. Differentiate sample times, not callback times.
    in.planner->yaw_rate = consecutive && dt > 1e-3
        ? std::clamp(std::remainder(target.yaw - planner_yaw_, 2 * M_PI) / dt, -3.2, 3.2) : 0;
    planner_yaw_ = target.yaw;
  }
  const auto out = sw_.update(in);
  if (out) last_output_ = stamp;
  else if (active_) revoke();
  return out;
}

}  // namespace line_approach
