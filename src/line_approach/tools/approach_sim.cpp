// Closed-loop approach simulation. The controller is the library that will fly.
// Default: error-model perception. --perception runs the real detector on rendered scans.
#include "line_approach/approach.hpp"
#include "line_approach/perception.hpp"
#include "scene.hpp"
#include <algorithm>
#include <cmath>
#include <atomic>
#include <deque>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace line_approach {
namespace {
enum class Fault { none, blink, lost, gust_side, gust_up, inconsistent, corridor, takeover, abort,
                   odometry, wrong_wire, no_line, fence };

struct Scenario {
  const char* name;
  Fault fault;
  Phase when;     // the fault starts 0.5 to 3 s (align: 1.5 s) after this phase is entered
  Reason expect;
  bool in_loop;   // also run with the real detector
  bool vision;
};
const Scenario scenarios[] = {
    {"nominal", Fault::none, Phase::idle, Reason::finished, true, true},
    {"lidar_only", Fault::none, Phase::idle, Reason::finished, true, false},
    {"dropout_0.2s_hover", Fault::blink, Phase::hover, Reason::finished, false, true},
    {"lost_align_1.5s", Fault::blink, Phase::align, Reason::finished, false, true},
    {"lost_ascend", Fault::lost, Phase::ascend, Reason::line_lost, true, false},
    {"lost_hover", Fault::lost, Phase::hover, Reason::line_lost, true, true},
    {"gust_side_ascend", Fault::gust_side, Phase::ascend, Reason::lateral, false, true},
    {"gust_side_hover", Fault::gust_side, Phase::hover, Reason::lateral, true, false},
    {"gust_up_hover", Fault::gust_up, Phase::hover, Reason::gap, false, true},
    {"inconsistent_ascend", Fault::inconsistent, Phase::ascend, Reason::inconsistent, false, true},
    {"inconsistent_hover", Fault::inconsistent, Phase::hover, Reason::inconsistent, false, true},
    {"corridor_align", Fault::corridor, Phase::align, Reason::corridor, false, true},
    {"corridor_ascend", Fault::corridor, Phase::ascend, Reason::corridor, true, false},
    {"takeover_align", Fault::takeover, Phase::align, Reason::takeover, false, true},
    {"takeover_ascend", Fault::takeover, Phase::ascend, Reason::takeover, false, true},
    {"takeover_hover", Fault::takeover, Phase::hover, Reason::takeover, false, true},
    {"abort_ascend", Fault::abort, Phase::ascend, Reason::abort, false, true},
    {"odometry_ascend", Fault::odometry, Phase::ascend, Reason::odometry, false, true},
    {"wrong_wire_ascend", Fault::wrong_wire, Phase::ascend, Reason::line_lost, false, true},
    {"no_line", Fault::no_line, Phase::idle, Reason::no_line, false, true},
    {"fence", Fault::fence, Phase::idle, Reason::fence, false, true},
};

struct Options {
  bool perception = false;
  int seeds = 20, first = 1;
  double turbulence = 1, gust = 1;  // scale factors
  std::string only, csv, trace;
  int traced = 5;
};

struct Outcome {
  Phase phase = Phase::idle;
  Reason reason = Reason::none;
  double hover_lateral = 0, hover_gap = 0, hover_s = 0;      // worst errors, true geometry
  double min_gap = 1e9, min_cmd_gap = 1e9, react = nan_value; // seconds from fault to response
  double cmd_up = 0, cmd_up_final = 0, cmd_down = 0, cmd_xy = 0, cmd_xy_near = 0, cmd_acc = 0;
  double real_vz = 0, real_up_final = 0, jump = 0, duration = 0;
  int limited = 0;
  std::string failure, trace;
};

// Ornstein-Uhlenbeck noise with a given standard deviation and correlation time.
struct Drift {
  double sigma, tau, x = 0;
  double step(double dt, std::mt19937& rng) {
    x += -x * dt / tau + sigma * std::sqrt(2 * dt / tau) * std::normal_distribution<double>()(rng);
    return x;
  }
};

Outcome fly(const Scenario& sc, int seed, const Options& opt) {
  std::mt19937 rng(7919u * seed + 31u * unsigned(&sc - scenarios));
  std::uniform_real_distribution<double> u(-1, 1);
  const auto frac = [&] { return 0.5 * (u(rng) + 1); };

  // Site. The rendered world and the error model share the same surveyed geometry.
  Sensor sensor;
  sensor.mid360 = true;
  Config pc = survey(seed, sc.vision, sensor);
  const auto truth = [&](const Pose& body) { return view_from(seed, body, pc.robot_top_body); };
  const double yaw_wire = truth(Pose::Identity()).yaw_error;
  const Vec along(std::cos(yaw_wire), std::sin(yaw_wire), 0), left(-along.y(), along.x(), 0);
  const auto wire_z = [&](const Vec& p) {
    Pose at = Pose::Identity();
    at.translation() = p;
    return truth(at).gap + (at * pc.robot_top_body).z();
  };

  ApproachConfig ac;
  ac.robot_top_body = pc.robot_top_body;
  const double field = u(rng) > 0 ? 1 : -1;  // which side of the wire is the field
  ac.fence_normal = field * left;
  // Normally 1.5 m beyond the wire. In the fence case the wire itself is out of bounds.
  ac.fence_point = (sc.fault == Fault::fence ? 0.1 : -1.5) * field * left;
  Approach control(ac);
  std::unique_ptr<Perception> detector;
  if (opt.perception) detector = std::make_unique<Perception>(pc);

  // Vehicle: px4ctrl law (Kp 4, Kv 3.5, no integral) with 0.1 s attitude and thrust lag.
  const double dt = 0.005;
  Vec p = -(sc.fault == Fault::fence ? -0.4 * field : 0.4 * u(rng)) * left + 0.5 * u(rng) * along;
  p.z() = wire_z(p) - 3.0 - pc.robot_top_body.z() + 0.1 * u(rng);
  double yaw = yaw_wire + 0.2 * u(rng);
  Vec v = Vec::Zero(), thrust = Vec::Zero();
  Setpoint plan;
  plan.p = p;
  plan.v = 0.15 * u(rng) * along;  // the planner may still be moving at handover
  plan.yaw = yaw;
  v = plan.v;
  const double wind_dir = pi * u(rng), wind = 0.4 * frac(), lift = 0.12 * u(rng);
  const Vec steady(wind * std::cos(wind_dir), wind * std::sin(wind_dir), lift);
  Drift gust[3] = {{0.05 * opt.turbulence, 1.5}, {0.05 * opt.turbulence, 1.5},
                   {0.025 * opt.turbulence, 1.5}};
  Drift odom[3] = {{0.004, 1}, {0.004, 1}, {0.004, 1}}, speed[3] = {{0.02, .3}, {0.02, .3}, {0.02, .3}};
  const double grade = sc.vision ? 1.0 : 1.5;  // lidar alone is noisier close in
  Drift seen[3] = {{0.006 * grade, 1}, {0.006 * grade, 1}, {0.003, 1}};
  const Vec seen_bias(0.006 * u(rng), 0.006 * u(rng), 0);
  const double gust_sign = u(rng) > 0 ? 1 : -1;

  Outcome out;
  const auto fail = [&](const std::string& why) { if (out.failure.empty()) out.failure = why; };
  std::deque<std::pair<double, Sighting>> pipe;  // delivery time, result
  std::unique_ptr<Handover> handover;
  Setpoint published = plan;
  Phase phase = Phase::idle;
  double entered = 0, fault_at = -1, stopped = -1, after = 0.5 + (sc.when == Phase::align ? 1.0 : 2.5) * frac(), end = 250;
  double settled_at = -1;
  bool have_prev = false, climbed = false;
  Setpoint prev = plan;
  std::ostringstream trace;
  trace << std::fixed << std::setprecision(7);
  const bool tracing = !opt.trace.empty() && seed < opt.first + opt.traced;

  for (int k = 0; k * dt < end; ++k) {
    const double t = k * dt;
    const bool faulty = fault_at >= 0 && t >= fault_at;
    // Vehicle.
    Vec disturbance = steady;
    for (int i = 0; i < 3; ++i) disturbance[i] += gust[i].step(dt, rng);
    if (faulty && t < fault_at + 1.5) {
      const double pulse = 0.5 * (1 - std::cos(2 * pi * (t - fault_at) / 1.5)) * opt.gust;
      if (sc.fault == Fault::gust_side) disturbance += 2.5 * gust_sign * pulse * left;
      if (sc.fault == Fault::gust_up) disturbance += Vec(0, 0, 2.2 * pulse);
    }
    Vec pe = p, ve = v;
    for (int i = 0; i < 3; ++i) { pe[i] += odom[i].step(dt, rng); ve[i] += speed[i].step(dt, rng); }
    const Vec demand = published.a + 4.0 * (published.p - pe) + 3.5 * (published.v - ve);
    thrust += (demand - thrust) * dt / 0.1;
    v += (thrust + disturbance) * dt;
    p += v * dt;
    yaw += (published.yaw_rate + 4.0 * std::remainder(published.yaw - yaw, 2 * pi)) * dt;
    const Vec up = (thrust + Vec(0, 0, 9.81)).normalized();
    const Vec side = up.cross(Vec(std::cos(yaw), std::sin(yaw), 0)).normalized();
    Pose body = Pose::Identity();
    body.linear() << side.cross(up), side, up;
    body.translation() = p;
    const View now = truth(body);

    // Perception at 10 Hz with 100 ms latency.
    if (k % 20 == 0 && phase != Phase::retreat && phase != Phase::done && stopped < 0) {
      const int tick = k / 20;
      const bool blind = sc.fault == Fault::no_line || (faulty && sc.fault == Fault::lost) ||
          (faulty && sc.fault == Fault::blink &&
           t < fault_at + (sc.when == Phase::hover ? 0.2 : 1.5));
      Sighting s;
      s.stamp = t;
      if (detector) {
        sensor.target = !blind;
        sensor.intruder = faulty && sc.fault == Fault::corridor;
        const auto r = detector->update(render(seed, tick, now, sc.vision, sensor).frame);
        s.confirmed = r.status == Status::confirmed;
        s.inconsistent = r.status == Status::inconsistent;
        s.corridor_clear = !s.confirmed || r.corridor_clear;
        s.foot = r.foot_world;
        s.yaw = s.confirmed ? r.yaw_error + std::atan2(body.linear()(1, 0), body.linear()(0, 0)) : 0;
      } else {
        const double e = seen[0].step(0.1, rng), h = seen[1].step(0.1, rng), a = seen[2].step(0.1, rng);
        s.confirmed = !blind && (frac() > 0.01 || sc.fault == Fault::blink);
        s.inconsistent = faulty && sc.fault == Fault::inconsistent;
        if (s.inconsistent) s.confirmed = false;
        s.corridor_clear = !(faulty && sc.fault == Fault::corridor);
        const Vec top = body * pc.robot_top_body + (pe - p);
        s.foot = top + (now.lateral + e + seen_bias.x()) * left + Vec(0, 0, now.gap + h + seen_bias.y());
        s.yaw = std::remainder(yaw_wire + a + (seed % 2 ? pi : 0), 2 * pi);  // axis, sign unknown
        if (faulty && sc.fault == Fault::wrong_wire) s.foot += -1.2 * left - Vec(0, 0, 0.83);
      }
      pipe.emplace_back(t + 0.1, s);
    }
    if (k % 2) continue;

    // Controller and command switch at 100 Hz. The planner keeps its own setpoint.
    const double h = 2 * dt;
    if (t < 1.0) plan.p += plan.v * h;
    ApproachInput in;
    in.stamp = t;
    in.start = t >= 1.0 && t < 1.5;
    in.reference = published;
    in.vehicle.p = pe;
    in.vehicle.v = ve;
    in.vehicle.R = body.linear();
    in.odometry_ok = !(faulty && sc.fault == Fault::odometry);
    in.takeover = faulty && sc.fault == Fault::takeover;
    in.abort = faulty && sc.fault == Fault::abort;
    in.finish = phase == Phase::hover && t - entered > 20;
    if (!pipe.empty() && pipe.front().first <= t) {
      in.sighting = pipe.front().second;
      pipe.pop_front();
    }
    ApproachOutput o;
    if (!handover) o = control.update(in);
    else o.phase = Phase::done;
    if (o.phase != phase) {
      phase = o.phase;
      entered = t;
      if (phase == sc.when && fault_at < 0 && sc.fault != Fault::none) fault_at = t + after;
      if (phase == Phase::ascend) climbed = true;
      if (faulty && sc.fault != Fault::blink && std::isnan(out.react) &&
          (phase == Phase::retreat || phase == Phase::idle)) out.react = t - fault_at;
      if (phase == Phase::idle && t > 1) {  // released: the pilot has the vehicle
        out.reason = o.reason;
        stopped = t;
        end = t + 1;
      }
      if (phase == Phase::done) {
        out.reason = o.reason;
        plan.p = o.setpoint.p + Vec(0.12 * u(rng), 0.12 * u(rng), 0.05 * u(rng));
        plan.v = Vec(0.1 * u(rng), 0.1 * u(rng), 0);
        plan.yaw = o.setpoint.yaw + 0.1 * u(rng);
        handover = std::make_unique<Handover>(o.setpoint, plan);
        control.release();
      }
    }
    const bool ours = o.active || handover;
    if (stopped >= 0 && o.active) fail("published after release");
    if (handover) {
      if (t > entered) {
        plan.p += plan.v * h;
        published = handover->step(plan, h);
        if (handover->settled() && settled_at < 0) { settled_at = t; end = t + 1; }
      } else {
        published = o.setpoint;
      }
    } else if (o.active) {
      published = o.setpoint;
    } else {
      published = plan;
      if (stopped >= 0) { published = Setpoint(); published.p = p; published.yaw = yaw; }
    }

    // Audit from the published stream and the true geometry only.
    if (ours && have_prev) {
      const Vec dv = published.v - prev.v;
      out.cmd_acc = std::max(out.cmd_acc, dv.norm() / h);
      out.jump = std::max(out.jump, (published.p - prev.p - published.v * h).norm());
      out.jump = std::max(out.jump, std::abs(std::remainder(published.yaw - prev.yaw, 2 * pi) -
                                            published.yaw_rate * h));
      Vec top = Vec(std::cos(published.yaw), std::sin(published.yaw), 0) * pc.robot_top_body.x() +
                Vec(-std::sin(published.yaw), std::cos(published.yaw), 0) * pc.robot_top_body.y();
      top += published.p + Vec(0, 0, pc.robot_top_body.z());
      const double cmd_gap = wire_z(published.p) - top.z();
      out.min_cmd_gap = std::min(out.min_cmd_gap, cmd_gap);
      out.cmd_up = std::max(out.cmd_up, published.v.z());
      if (cmd_gap < ac.target_gap + 1.0) out.cmd_up_final = std::max(out.cmd_up_final, published.v.z());
      out.cmd_down = std::max(out.cmd_down, -published.v.z());
      const double xy = published.v.head<2>().norm();
      const bool near = climbed && !handover;
      (near ? out.cmd_xy_near : out.cmd_xy) = std::max(near ? out.cmd_xy_near : out.cmd_xy, xy);
      if (!handover && ac.fence_normal.dot(published.p - ac.fence_point) < -1e-6) fail("command crossed fence");
      out.limited += o.limited;
    }
    prev = published;
    have_prev = stopped < 0;
    out.min_gap = std::min(out.min_gap, now.gap);
    if (ours && !handover) {
      out.real_vz = std::max(out.real_vz, std::abs(v.z()));
      if (now.gap < ac.target_gap + 1.0) out.real_up_final = std::max(out.real_up_final, v.z());
    }
    if (phase == Phase::hover && t - entered > 5 && (!faulty || sc.fault == Fault::blink)) {
      out.hover_lateral = std::max(out.hover_lateral, std::abs(now.lateral));
      out.hover_gap = std::max(out.hover_gap, std::abs(now.gap - ac.target_gap));
      out.hover_s += h;
    }
    if (tracing)
      trace << sc.name << ',' << seed << ',' << t << ',' << name(phase) << ',' << ours << ','
            << faulty << ',' << published.p.x() << ',' << published.p.y() << ',' << published.p.z()
            << ',' << published.v.x() << ',' << published.v.y() << ',' << published.v.z() << ','
            << published.yaw << ',' << now.gap << ',' << now.lateral << ',' << now.yaw_error << ','
            << o.gap << ',' << o.lateral << '\n';
    out.duration = t;
  }
  out.phase = phase;
  out.trace = trace.str();

  const bool released = sc.expect == Reason::takeover || sc.expect == Reason::odometry;
  if (out.reason != sc.expect)
    fail(std::string("ended as ") + name(out.reason) + " in " + name(phase));
  if (phase != (released ? Phase::idle : Phase::done)) fail("did not finish");
  if (!released && settled_at < 0) fail("handover did not settle");
  if (out.min_gap < ac.min_gap) fail("true gap below minimum");
  if (out.min_cmd_gap < ac.min_gap) fail("command gap below minimum");
  if (out.cmd_up > .3 + 1e-6 || out.cmd_down > .3 + 1e-6) fail("vertical speed");
  if (out.cmd_up_final > .1 + 1e-6) fail("final climb speed");
  if (out.cmd_xy > .5 + 1e-6 || out.cmd_xy_near > .2 + 1e-6) fail("horizontal speed");
  if (sc.fault != Fault::gust_up && (out.real_vz > .3 || out.real_up_final > .1))
    fail("true vertical speed");
  if (out.cmd_acc > .3 + 1e-6) fail("command acceleration");
  if (out.jump > 1e-6) fail("command jump");
  if (sc.expect == Reason::finished && out.hover_s < 10) fail("hover not evaluated");
  if (sc.expect == Reason::finished && (out.hover_lateral > .05 || out.hover_gap > .05))
    fail("hover accuracy");
  if (released && !(out.react <= 0.011)) fail("slow release");
  if ((sc.fault == Fault::lost || sc.fault == Fault::wrong_wire) &&
      !(out.react <= (opt.perception ? 0.75 : 0.45))) fail("slow loss response");
  if (sc.fault == Fault::corridor && sc.when == Phase::align && climbed) fail("climbed while blocked");
  return out;
}

int simulate(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    const auto value = [&]() -> std::string {
      if (++i >= argc) throw std::invalid_argument("missing value for " + key);
      return argv[i];
    };
    if (key == "--perception") opt.perception = true;
    else if (key == "--seeds") opt.seeds = std::stoi(value());
    else if (key == "--first-seed") opt.first = std::stoi(value());
    else if (key == "--turbulence") opt.turbulence = std::stod(value());
    else if (key == "--gust") opt.gust = std::stod(value());
    else if (key == "--only") opt.only = value();
    else if (key == "--csv") opt.csv = value();
    else if (key == "--trace") opt.trace = value();
    else throw std::invalid_argument("approach_sim [--perception] [--seeds N] [--first-seed N] [--turbulence X] "
                                     "[--gust X] [--only SCENARIO] [--csv FILE] [--trace FILE]");
  }
  std::vector<std::pair<const Scenario*, int>> jobs;
  for (const auto& sc : scenarios)
    if ((opt.only.empty() || opt.only == sc.name) && (!opt.perception || sc.in_loop))
      for (int s = opt.first; s < opt.first + opt.seeds; ++s) jobs.emplace_back(&sc, s);
  if (jobs.empty()) throw std::invalid_argument("nothing to run");
  std::vector<Outcome> results(jobs.size());
  std::atomic<std::size_t> next{0};
  std::vector<std::future<void>> pool;
  const unsigned workers = std::clamp(std::thread::hardware_concurrency(), 1u, 12u);
  for (unsigned w = 0; w < workers; ++w)
    pool.push_back(std::async(std::launch::async, [&] {
      for (std::size_t j; (j = next++) < jobs.size();) results[j] = fly(*jobs[j].first, jobs[j].second, opt);
    }));
  for (auto& f : pool) f.get();

  std::ofstream csv, trace;
  if (!opt.csv.empty()) {
    csv.open(opt.csv);
    csv << "scenario,seed,pass,failure,reason,react_s,hover_s,hover_lateral_m,hover_gap_m,min_gap_m,"
           "min_cmd_gap_m,cmd_up,cmd_up_final,cmd_down,cmd_xy_far,cmd_xy_near,cmd_acc,cmd_jump,real_vz,real_up_final,limited,duration_s\n";
  }
  if (!opt.trace.empty()) {
    trace.open(opt.trace);
    trace << "scenario,seed,t,phase,active,fault,px,py,pz,vx,vy,vz,yaw,gap,lateral,yaw_error,est_gap,est_lateral\n";
  }
  std::cout << "scenario,passed,runs,worst_hover_lateral_m,worst_hover_gap_m,min_gap_m,min_cmd_gap_m,max_react_s,max_cmd_acc,max_real_vz,max_real_up_final\n";
  std::cout << std::fixed << std::setprecision(4);
  bool ok = true;
  for (std::size_t j = 0; j < jobs.size();) {
    const Scenario* sc = jobs[j].first;
    int pass = 0, runs = 0;
    double lat = 0, gap = 0, low = 1e9, cmd = 1e9, react = 0, acc = 0, vz = 0, vf = 0;
    std::ostringstream why;
    for (; j < jobs.size() && jobs[j].first == sc; ++j) {
      const auto& r = results[j];
      ++runs;
      pass += r.failure.empty();
      if (!r.failure.empty()) why << "  " << sc->name << " seed " << jobs[j].second << ": " << r.failure << '\n';
      lat = std::max(lat, r.hover_lateral); gap = std::max(gap, r.hover_gap);
      low = std::min(low, r.min_gap); cmd = std::min(cmd, r.min_cmd_gap);
      if (r.react > react) react = r.react;
      acc = std::max(acc, r.cmd_acc); vz = std::max(vz, r.real_vz); vf = std::max(vf, r.real_up_final);
      if (csv.is_open())
        csv << sc->name << ',' << jobs[j].second << ',' << r.failure.empty() << ',' << r.failure << ','
            << name(r.reason) << ',' << r.react << ',' << r.hover_s << ',' << r.hover_lateral << ','
            << r.hover_gap << ',' << r.min_gap << ',' << r.min_cmd_gap << ',' << r.cmd_up << ','
            << r.cmd_up_final << ',' << r.cmd_down << ',' << r.cmd_xy << ',' << r.cmd_xy_near << ','
            << r.cmd_acc << ',' << r.jump << ',' << r.real_vz << ',' << r.real_up_final << ',' << r.limited << ',' << r.duration << '\n';
      if (trace.is_open()) trace << r.trace;
    }
    std::cout << sc->name << ',' << pass << ',' << runs << ',' << lat << ',' << gap << ',' << low << ','
              << cmd << ',' << react << ',' << acc << ',' << vz << ',' << vf << '\n';
    std::cerr << why.str();
    ok &= pass == runs;
  }
  return ok ? 0 : 2;
}
}  // namespace
}  // namespace line_approach

int main(int argc, char** argv) {
  try {
    return line_approach::simulate(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
