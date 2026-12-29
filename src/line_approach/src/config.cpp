#include "line_approach/types.hpp"
#include <yaml-cpp/yaml.h>
#include <array>
#include <stdexcept>
#include <type_traits>

namespace line_approach {
Config load_config(const std::string& path) {
  auto root = YAML::LoadFile(path);
  if (!root.IsMap()) throw std::invalid_argument("YAML mapping required");
  Config c;
  auto read = [&](const char* key, auto& value) {
    using T = std::decay_t<decltype(value)>;
    value = root[key].as<T>();
    root.remove(key);
  };
  auto vec = [&](const char* key) {
    std::array<double, 3> v{};
    read(key, v);
    return Vec(v[0], v[1], v[2]);
  };
  c.robot_top_body = vec("robot_top_body");
  c.prior_world = vec("prior_world");
  c.camera.body_from_camera.translation() = vec("camera_translation_body");
  std::array<double, 9> r{};
  read("camera_rotation_body", r);
  c.camera.body_from_camera.linear() = Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>>(r.data());
  read("width", c.camera.width);
  read("height", c.camera.height);
  read("fx", c.camera.fx);
  read("fy", c.camera.fy);
  read("cx", c.camera.cx);
  read("cy", c.camera.cy);
  read("enable_vision", c.enable_vision);
  read("prior_yaw", c.prior_yaw);
  read("prior_lateral_gate", c.prior_lateral_gate);
  read("prior_height_gate", c.prior_height_gate);
  read("prior_yaw_gate", c.prior_yaw_gate);
  read("ambiguity_margin", c.ambiguity_margin);
  read("roi_along", c.roi_along);
  read("roi_cross", c.roi_cross);
  read("roi_above", c.roi_above);
  read("inlier_m", c.inlier_m);
  read("min_span", c.min_span);
  read("min_inliers", c.min_inliers);
  read("min_side_fraction", c.min_side_fraction);
  read("window_s", c.window_s);
  read("window_inliers", c.window_inliers);
  read("vision_range", c.vision_range);
  read("vision_lateral_gate", c.vision_lateral_gate);
  read("vision_yaw_gate", c.vision_yaw_gate);
  read("max_skew", c.max_skew);
  read("max_age", c.max_age);
  read("confirm_frames", c.confirm_frames);
  read("corridor_radius", c.corridor_radius);
  if (root.size()) throw std::invalid_argument("unknown YAML key: " + root.begin()->first.as<std::string>());
  return c;
}
}  // namespace line_approach
