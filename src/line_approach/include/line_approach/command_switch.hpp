#pragma once

#include "line_approach/approach.hpp"
#include "line_approach/timing.hpp"

// Decides whose setpoints reach the flight controller. No ROS.
namespace line_approach {

enum class Source { none, planner, approach };
const char* name(Source source);

struct SwitchInput {
  double stamp = 0;
  bool takeover = false;
  std::optional<Setpoint> vehicle;            // measured pose at rest, absent when odometry is stale
  std::optional<Setpoint> planner, approach;  // absent when stale
};

class CommandSwitch {
 public:
  // Until an approach has run, planner setpoints pass unchanged. An approach takes over
  // smoothly. Afterwards the planner is accepted again only close to the vehicle, and is
  // blended in from the last approach setpoint or, after a pause, from the vehicle pose.
  std::optional<Setpoint> update(const SwitchInput& in);
  void interrupt();
  Source source() const { return source_; }
  bool blending() const { return handover_.has_value(); }

  static constexpr double max_offset = 0.5;  // m, largest offset ever blended away

 private:
  std::optional<Setpoint> publish(const Setpoint& target, double stamp);
  void silence();

  Source source_ = Source::none;
  std::optional<Setpoint> last_;
  double last_stamp_ = 0;
  std::optional<Handover> handover_;
  bool approach_blocked_ = false;  // an interrupted approach must stop before the next one
  bool planner_gated_ = false;
};

// One event in, at most one fresh output. Timers can revoke, never publish.
class CommandRouter {
 public:
  using Ns = timing::Ns;
  std::optional<Setpoint> handle(timing::Now now, bool manual, const std::optional<Setpoint>& pose,
                                 Source event = Source::none, Ns stamp = 0,
                                 const Setpoint& target = {}, std::uint32_t session = 0);
  void reset_clock();
  Source source() const { return sw_.source(); }
  bool blending() const { return sw_.blending(); }
 private:
  CommandSwitch sw_;
  timing::Stream planner_, approach_;
  double planner_yaw_ = 0;
  Ns last_output_ = 0;
  std::optional<std::uint32_t> active_, blocked_;
  void revoke();
};

}  // namespace line_approach
