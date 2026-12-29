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

// Closest approach of the ray o + t*d and the line p + s*u. Unit directions.
struct Approach { double t, s, distance; };
Approach approach(const Vec& o, const Vec& d, const Vec& p, const Vec& u) {
  const Vec n = d.cross(u), w = p - o;
  const double n2 = n.squaredNorm();
  if (n2 < 1e-9) return {-1, 0, 1e9};
  return {w.cross(u).dot(n) / n2, w.cross(d).dot(n) / n2, std::abs(w.dot(n)) / std::sqrt(n2)};
}
}  // namespace

Config survey(int seed, bool vision, const Sensor& sensor) {
  const Site s(seed);
  Config c;
  c.enable_vision = vision;
  c.prior_yaw = s.yaw + s.heading;
  c.prior_world = Vec(0, 0, 8 + s.height) + s.bias * s.normal();
  c.camera.body_from_camera.translation() = Vec(0.14, 0.035, 0.07);
  c.robot_top_body = Vec(0.04, -0.03, 0.3);
  if (sensor.mid360) {
    c.window_s = 5.0;
    c.roi_along = 12.0;
    c.inlier_m = 0.08;  // range noise plus angular noise at 8 m slant range
    c.min_side_fraction = 0.08;
  }
  return c;
}

Example make_scene(int seed, int tick, double gap, bool vision, const Sensor& sensor) {
  const double phase = seed + tick * 0.075;
  return render(seed, tick, {0.45 * std::sin(phase), 0.31 * std::cos(phase), gap,
                             0.22 * std::sin(phase + 0.4), 0.035 * std::cos(phase),
                             0.024 * std::sin(phase)}, vision, sensor);
}

View view_from(int seed, const Pose& body, const Vec& robot_top_body) {
  const Site s(seed);
  const Vec top = body * robot_top_body;
  const double x = s.axis().dot(top);
  const Eigen::Matrix3d R = body.linear();
  return {x, -s.normal().dot(top), 8 + s.curvature * x * x - top.z(),
          std::remainder(s.yaw - std::atan2(R(1, 0), R(0, 0)), 2 * pi),
          std::atan2(R(2, 1), R(2, 2)), std::asin(-R(2, 0))};
}

Example render(int seed, int tick, const View& view, bool vision, const Sensor& sensor) {
  const Site s(seed);
  const auto c = survey(seed, vision, sensor);
  Example ex;
  Frame& f = ex.frame;
  f.stamp = 1.0 + 0.1 * tick;
  const double station = view.station, gap = view.gap;
  ex.gap = gap;
  ex.lateral = view.lateral;
  ex.yaw_error = view.yaw_error;
  const auto wire = [&](double x, double y, double z) -> Vec {
    return Vec(0, 0, 8 + z + s.curvature * x * x) + s.axis() * x + s.normal() * y;
  };
  ex.foot = wire(station, 0, 0);
  const Vec top = ex.foot - ex.lateral * s.normal() - gap * Vec::UnitZ();
  f.world_from_body.linear() = (Eigen::AngleAxisd(s.yaw - ex.yaw_error, Vec::UnitZ()) *
      Eigen::AngleAxisd(view.pitch, Vec::UnitY()) *
      Eigen::AngleAxisd(view.roll, Vec::UnitX())).toRotationMatrix();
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
  std::vector<std::pair<double,double>> layout{{0, 0}, {-1.2, -0.83}, {-2.15, -0.32}};
  if (sensor.intruder) layout.push_back({0.6, -0.5});
  for (const auto& yz : layout) {
    if (!sensor.target && &yz == layout.data()) continue;
    for (int i = 0; !sensor.mid360 && i < 320; ++i)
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
  if (sensor.mid360) {
    // First return per ray, uniform over the solid angle of the tilted field of view.
    const Eigen::Matrix3d mount =
        f.world_from_body.linear() * Eigen::AngleAxisd(sensor.tilt, Vec::UnitY()).toRotationMatrix();
    const double low = std::sin(-7 * pi / 180), high = std::sin(52 * pi / 180);
    const Vec pole = 3.5 * s.axis() - 0.7 * s.normal(), arm = 3.5 * s.axis() + Vec(0, 0, 7.7);
    for (int i = 0; i < sensor.rays; ++i) {
      const double az = pi * u(rng), sz = low + (high - low) * (u(rng) + 1) / 2;
      const double c_el = std::sqrt(1 - sz * sz);
      const Vec d = mount * Vec(c_el * std::cos(az), c_el * std::sin(az), sz);
      double range = 40;
      for (const auto& yz : layout) {
        if (!sensor.target && &yz == layout.data()) continue;
        double x = station, off = 0;
        Approach hit{};
        for (int k = 0; k < 3; ++k) {  // Newton steps onto the sagging curve
          const Vec tangent = (s.axis() + 2 * s.curvature * x * Vec::UnitZ()).normalized();
          hit = approach(lidar, d, wire(x, yz.first, yz.second), tangent);
          off = hit.s * tangent.dot(s.axis());
          x = std::clamp(x + off, -25.0, 25.0);
        }
        // A ray almost along the wire may not converge. It then meets the extended tangent, metres
        // below the real wire, which must not count as a return.
        if (std::abs(off) < 0.5 && hit.t > 0.4 && hit.distance < sensor.wire_d / 2)
          range = std::min(range, hit.t);
      }
      const auto post = approach(lidar, d, pole, Vec::UnitZ());
      if (post.t > 0.4 && post.distance < 0.15 && post.s < 9.5) range = std::min(range, post.t);
      const auto beam = approach(lidar, d, arm, s.normal());
      if (beam.t > 0.4 && beam.distance < 0.04 && std::abs(beam.s) < 2.5)
        range = std::min(range, beam.t);
      for (const Post& q : sensor.posts) {
        const auto hit = approach(lidar, d, q.base, Vec::UnitZ());
        if (hit.t < 0.4 || hit.distance >= q.radius) continue;
        const double front = hit.t - std::sqrt(q.radius * q.radius - hit.distance * hit.distance) /
                                         std::hypot(d.x(), d.y());
        const double z = (lidar + front * d - q.base).z();
        if (front > 0.1 && z > 0 && z < q.height) range = std::min(range, front);
      }
      if (range >= 40) continue;
      // 1.5 cm range noise and 0.15 deg angular noise.
      const Vec jitter(noise(rng), noise(rng), noise(rng));
      f.points_world.push_back(lidar + (range + 1.5 * noise(rng)) * d + 0.26 * range * jitter);
    }
    for (int i = 0; i < sensor.stray; ++i)  // sporadic airborne returns
      f.points_world.push_back(top + Vec(9 * u(rng), 9 * u(rng), 3 + 4 * u(rng)));
    // The detector only sees estimated odometry: 5 mm and 0.1 deg per-frame error.
    Pose error = Pose::Identity();
    error.linear() = Eigen::AngleAxisd(0.17 * noise(rng), Vec(u(rng), u(rng), u(rng)).normalized())
                         .toRotationMatrix();
    error.translation() = 0.5 * Vec(noise(rng), noise(rng), noise(rng));
    const Pose estimated = f.world_from_body * error;
    const Pose shift = estimated * f.world_from_body.inverse();
    for (auto& p : f.points_world) p = shift * p;
    f.world_from_body = estimated;
  }
  // A pole and a transverse arm. Noise is sampled independently, including out-of-ROI points.
  for (int i = 0; !sensor.mid360 && i < 190; ++i) {
    observe(Vec(0,0,5.5 + 4 * u(rng)) + 3.5 * s.axis() - 0.7 * s.normal());
    observe(Vec(0,0,7.7) + 3.5 * s.axis() + 2.5 * u(rng) * s.normal());
  }
  for (int i = 0; !sensor.mid360 && i < 1300; ++i)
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
