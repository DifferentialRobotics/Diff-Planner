#include "line_approach/command_switch.hpp"

#include <algorithm>

namespace line_approach {

const char* name(Source s) {
  constexpr const char* names[] = {"none", "planner", "approach"};
  return names[int(s)];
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
  if (in.takeover && (source_ == Source::approach || in.approach)) {
    silence();
    approach_blocked_ = in.approach.has_value();
    planner_gated_ = true;
    return {};
  }

  if (in.approach && !approach_blocked_) {
    if (source_ != Source::approach) {
      handover_.reset();
      if (last_ && in.stamp - last_stamp_ < 0.1) {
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
    if (ended && last_ && (in.planner->p - last_->p).norm() <= max_offset) {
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

}  // namespace line_approach
