#include "line_approach/perception.hpp"
#include "scene.hpp"
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace line_approach;

namespace {
int cases = 0;
void check(bool pass, const char* what) {
  if (!pass) throw std::runtime_error(what);
  std::cout << "PASS " << ++cases << "  " << what << '\n';
}
void line(Frame& f, double y, double z, bool one_side = false) {
  for (int i = -110; i <= 110; ++i) {
    const double x = i * 0.05;
    if (std::abs(x) < 1.6 || (one_side && x < 0)) continue;
    f.points_world.emplace_back(x, y, z + 0.004 * x * x);
  }
}
Frame sample(double y = 0.15) {
  Frame f;
  f.world_from_body.translation() = Vec(0, 0, 2.2);
  line(f, y, 4);
  f.bgr = cv::Mat(480, 640, CV_8UC3, cv::Scalar(230, 211, 166));
  int u = cvRound(319.5 + 450 * y / 1.8);
  cv::line(f.bgr, {u,0}, {u,479}, cv::Scalar(41,45,47), 4);
  return f;
}

void run() {
  Config c;
  Perception p(c);
  auto f = sample();
  auto next = [&]() {
    f.stamp += .1;
    f.image_stamp = f.stamp + .01;
    return p.update(f);
  };
  check(next().status == Status::tracking && next().status == Status::tracking,
        "two acquisition frames do not expose pose");
  auto r = next();
  check(r.status == Status::confirmed && std::abs(r.gap - 1.5) < 0.001 &&
        std::abs(r.lateral - .15) < .003 && std::abs(r.yaw_error) < .001 &&
        (r.foot_world - Vec(0,.15,4)).norm() < .003 && r.vision.support > 0,
        "ENU, robot-top gap, positive left sign, independent image support");
  check(p.update(f).status == Status::invalid && next().hits == 1,
        "duplicate timestamp invalidates the track");
  next(); next();
  f.stamp += .31;
  check(next().hits == 1, "long dropout requires re-acquisition");
  next(); next();
  {
    const Cloud seen = f.points_world;
    const auto miss = [&](int frames) {
      f.points_world.clear();
      bool silent = true;
      for (int i = 0; i < frames; ++i) silent &= next().status == Status::no_target;
      f.points_world = seen;
      return silent;
    };
    check(miss(1) && next().status == Status::confirmed, "one failed fit keeps the confirmation");
    check(miss(5) && next().hits == 1, "repeated failed fits need full confirmation");
    next(); next();
    miss(1);
    f.points_world.clear();
    line(f, 0.40, 4);
    check(next().status != Status::confirmed, "a shifted wire cannot inherit the confirmation");
    p.reset();
    f = sample();
    next(); next(); next();
  }
  f.bgr = sample(.37).bgr;
  check(next().status == Status::inconsistent, "22 cm systematic camera offset");
  f.bgr = cv::Scalar(220,220,220);
  check(next().status == Status::vision_missing, "blank sky never confirms near target");
  f.bgr = sample().bgr;
  f.stamp += .1;
  f.image_stamp = f.stamp - .08;
  check(p.update(f).status == Status::vision_missing, "stale image");
  f.bgr.release();
  check(next().status == Status::vision_missing, "no automatic downgrade");
  c.enable_vision = false;
  p = Perception(c);
  next(); next();
  check(next().status == Status::confirmed, "explicit radar-only mode");
  f.points_world.clear();
  line(f, -1.2, 3.2);
  r = next();
  check(r.status == Status::no_target && std::isnan(r.gap) && !r.foot_world.allFinite(),
        "target missing, other wire remains, no stale pose");
  f = sample(.21);
  p.reset();
  line(f, -.21, 4);
  check(next().status == Status::ambiguous, "equally plausible wires rejected");
  f = sample(-.19);
  p.reset();
  line(f, -.19, 3.1);
  next(); next();
  r = next();
  check(r.status == Status::confirmed && r.candidates >= 2 &&
        std::abs(r.gap - 1.5) < .001 && std::abs(r.lateral + .19) < .001,
        "vertically stacked wires, negative lateral, no nearest-wire shortcut");
  f.points_world.clear();
  line(f, .2, 4, true);
  check(next().status == Status::no_target, "no extrapolation from one side");
  f.points_world.assign(20001, Vec(0,0,4));
  check(next().status == Status::no_target, "ROI overload rejects the entire frame");
  f.points_world.assign(30000, Vec(25,0,4));
  f.points_world.emplace_back(nan_value,0,3);
  line(f, .1, 4);
  check(next().hits == 1, "ROI clipping precedes fitting; NaN discarded");
  f.world_from_body.linear()(0,0) = -1;
  check(next().status == Status::invalid, "reject reflected pose");
  c.camera.body_from_camera.linear()(1,0) = -1;
  bool failed = false;
  try { Perception bad(c); } catch (const std::invalid_argument&) { failed = true; }
  check(failed, "reject mirrored camera extrinsics");
  c = Config();
  c.enable_vision = false;
  c.prior_yaw = pi;
  p = Perception(c);
  f = sample(.15);
  f.world_from_body.linear() = Eigen::AngleAxisd(-pi + .04, Vec::UnitZ()).toRotationMatrix();
  next(); next();
  r = next();
  check(r.status == Status::confirmed && std::abs(r.yaw_error + .04) < 1e-4 &&
        std::abs(r.lateral + .15) < .001, "line orientation across +/- pi");
  const auto ex = make_scene(7, 10, 1.5, true);
  p = Perception(survey(7, true));
  f = ex.frame;
  next(); next();
  r = next();
  check(r.status == Status::confirmed && r.vision.found &&
        (r.foot_world - ex.foot).norm() < .05, "disturbed tilted pose with nonzero offsets");
  c = Config();
  c.enable_vision = false;
  c.prior_world.y() = .27;
  p = Perception(c);
  f = sample(.32);
  line(f, 0, 3.65);
  next(); next();
  r = next();
  check(r.status == Status::confirmed && r.candidates == 2 &&
        std::abs(r.lateral - .32) < .001,
        "two in-gate lines, select surveyed wire over closer parallel wire");
  f.points_world.clear();
  line(f, 0, 3.65);
  check(next().status == Status::ambiguous, "reject abrupt switch to an in-gate competitor");
  f.stamp += 1;
  check(next().status == Status::ambiguous && next().status == Status::ambiguous &&
        next().status == Status::ambiguous, "no reassignment after a long dropout");
  f = sample();
  p = Perception(Config());
  f.bgr = cv::Scalar(225, 211, 190);
  cv::line(f.bgr, {309,0}, {410,479}, cv::Scalar(38,40,41), 4);
  check(next().status == Status::inconsistent, "camera heading conflict");
  f.points_world.clear();
  check(next().status == Status::no_target, "image alone cannot supply range");
  int calls = 0;
  p = Perception(Config(), [&](const Frame&, const Wire&, const Config&) -> Vision {
    ++calls;
    return {true, .15, 0, 32};
  });
  f = sample();
  next(); next();
  check(next().status == Status::confirmed && calls == 3, "replaceable vision frontend");
  c = Config();
  c.enable_vision = false;
  c.window_s = 5;
  p = Perception(c);
  f = sample();
  bool steady = true;
  for (int i = 0; i < 40; ++i) steady &= next().status == Status::confirmed || i < 2;
  check(steady, "dense accumulated returns stay confirmed");
  f.points_world.clear();
  check(next().status == Status::no_target, "accumulated history cannot hide a vanished wire");
  bool gone = true;
  for (int i = 0; i < 60; ++i) gone &= next().status != Status::confirmed;
  check(gone, "a vanished wire never resumes from its history");
  p = Perception(c);
  f = sample();
  Cloud wire;  // sparse, as from one Mid-360 scan. Losing a dense scan would be real evidence.
  for (std::size_t i = 0; i < 12; ++i) wire.push_back(f.points_world[i * f.points_world.size() / 12]);
  f.points_world = wire;
  for (int i = 0; i < 40; ++i) next();
  f.points_world.clear();
  const bool withheld = next().status == Status::no_target;
  f.points_world = wire;
  check(withheld && next().status == Status::confirmed, "one frame short of returns keeps the confirmation");
  f.stamp += .1;
  f.image_stamp = f.stamp;
  f.world_from_body.translation().z() = nan_value;
  r = p.update(f);
  check(r.status == Status::invalid && std::isnan(r.lateral), "invalid odometry hides estimate");
}
}  // namespace

int main() {
  try { run(); }
  catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
  }
  return 0;
}
