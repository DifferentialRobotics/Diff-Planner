#include "scene.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <random>

namespace line_approach {
namespace {
struct Site {
  double yaw, curvature, bias, height, heading;
  explicit Site(int seed) {
    std::mt19937 gen(seed);
    std::uniform_real_distribution<double> u(-1, 1);
    yaw = pi * u(gen);
    curvature = 0.0055 + 0.0035 * u(gen);
    bias = 0.30 * u(gen);
    height = 0.26 * u(gen);
    heading = 0.12 * u(gen);
  }
  Vec axis() const { return Vec(std::cos(yaw), std::sin(yaw), 0); }
  Vec normal() const { return Vec(-std::sin(yaw), std::cos(yaw), 0); }
};
}  // namespace

Config survey(int seed, bool vision) {
  const Site s(seed);
  Config c;
  c.enable_vision = vision;
  c.prior_yaw = s.yaw + s.heading;
  c.prior_world = Vec(0, 0, 8 + s.height) + s.bias * s.normal();
  c.camera.body_from_camera.translation() = Vec(0.14, 0.035, 0.07);
  c.robot_top_body = Vec(0.04, -0.03, 0.3);
  return c;
}

Example make_scene(int seed, int tick, double gap, bool vision) {
  const Site s(seed);
  const auto c = survey(seed, vision);
  Example ex;
  Frame& f = ex.frame;
  f.stamp = 1.0 + 0.1 * tick;
  const double phase = seed + tick * 0.075;
  const double station = 0.45 * std::sin(phase);
  ex.gap = gap;
  ex.lateral = 0.31 * std::cos(phase);
  ex.yaw_error = 0.22 * std::sin(phase + 0.4);
  const auto wire = [&](double x, double y, double z) -> Vec {
    return Vec(0, 0, 8 + z + s.curvature * x * x) + s.axis() * x + s.normal() * y;
  };
  ex.foot = wire(station, 0, 0);
  const Vec top = ex.foot - ex.lateral * s.normal() - gap * Vec::UnitZ();
  f.world_from_body.linear() = (Eigen::AngleAxisd(s.yaw - ex.yaw_error, Vec::UnitZ()) *
      Eigen::AngleAxisd(0.024 * std::sin(phase), Vec::UnitY()) *
      Eigen::AngleAxisd(0.035 * std::cos(phase), Vec::UnitX())).toRotationMatrix();
  f.world_from_body.translation() = top - f.world_from_body.linear() * c.robot_top_body;
  const Vec lidar = f.world_from_body * Vec(0.13, -0.02, 0.06);
  std::mt19937 rng(1237u * seed + 79u * tick + unsigned(gap * 1000));
  std::uniform_real_distribution<double> u(-1, 1);
  std::normal_distribution<double> noise(0.0, 0.010);
  const auto observe = [&](Vec point) {
    const Vec v = f.world_from_body.linear().transpose() * (point - lidar);
    const double el = std::atan2(v.z(), std::hypot(v.x(), v.y())) * 180 / pi;
    if (el < -7 || el > 52 || u(rng) < -0.56) return;
    point += Vec(noise(rng), noise(rng), noise(rng));
    f.points_world.push_back(point);
  };
  const Pose camera_from_world = (f.world_from_body * c.camera.body_from_camera).inverse();
  if (vision) {
    f.image_stamp = f.stamp + 0.012;
    f.bgr.create(480, 640, CV_8UC3);
    for (int j = 0; j < 480; ++j)
      f.bgr.row(j).setTo(cv::Scalar(235, 200 + j / 20, 153 + j / 12));
  }
  // Curved target, lower parallel wire, track-side wire. All have the same appearance.
  for (const auto yz : {std::pair<double,double>{0, 0}, {-1.2, -0.83}, {-2.15, -0.32}}) {
    for (int i = 0; i < 320; ++i)
      observe(wire(station + 5.9 * u(rng), yz.first, yz.second));
    if (!vision) continue;
    cv::Point prev;
    bool visible = false;
    for (int j = -160; j <= 160; ++j) {
      const Vec p = camera_from_world * wire(station + 0.025 * j, yz.first, yz.second);
      if (p.z() < 0.1) { visible = false; continue; }
      const cv::Point pixel(cvRound(319.5 + 450 * p.x() / p.z()),
                            cvRound(239.5 + 450 * p.y() / p.z()));
      if (visible)
        cv::line(f.bgr, prev, pixel, cv::Scalar(53, 61, 61),
                 std::clamp(cvRound(5.0 / p.z()), 1, 7), cv::LINE_AA);
      prev = pixel;
      visible = true;
    }
  }
  // A pole and a transverse arm. Noise is sampled independently, including out-of-ROI points.
  for (int i = 0; i < 190; ++i) {
    observe(Vec(0,0,5.5 + 4 * u(rng)) + 3.5 * s.axis() - 0.7 * s.normal());
    observe(Vec(0,0,7.7) + 3.5 * s.axis() + 2.5 * u(rng) * s.normal());
  }
  for (int i = 0; i < 1300; ++i)
    observe(top + Vec(9 * u(rng), 9 * u(rng), 3 + 4 * u(rng)));
  std::shuffle(f.points_world.begin(), f.points_world.end(), rng);
  if (vision) {
    cv::line(f.bgr, {0, 330}, {639, 365}, cv::Scalar(90, 87, 74), 3, cv::LINE_AA);
    for (int i = 0; i < 450; ++i)
      f.bgr.at<cv::Vec3b>(rng() % 480, rng() % 640) = cv::Vec3b(70, 82, 66);
  }
  return ex;
}
}  // namespace line_approach
