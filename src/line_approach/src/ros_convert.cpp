#include "line_approach/ros_convert.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>

namespace line_approach {
namespace {
using Image = sensor_msgs::Image;
using Odom = nav_msgs::Odometry;
using Points = sensor_msgs::PointCloud2;
using Field = sensor_msgs::PointField;

template <class T>
T scalar(const uint8_t* src, bool swap) {
  T value;
  auto* dest = reinterpret_cast<uint8_t*>(&value);
  if (swap) std::reverse_copy(src, src + sizeof(T), dest);
  else std::memcpy(dest, src, sizeof(T));
  return value;
}
}  // namespace

Pose body_pose(const Odom& odom, bool imu_is_body) {
  const auto& child = odom.child_frame_id;
  if (odom.header.frame_id != "world" ||
      !(child.empty() || child == "body" || child == "base_link" ||
        (imu_is_body && child == "imu")))
    throw std::runtime_error("Expected world odometry with body-aligned child frame");
  const auto& p = odom.pose.pose.position;
  const auto& q = odom.pose.pose.orientation;
  const Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
  Pose pose = Pose::Identity();
  pose.translation() = Vec(p.x, p.y, p.z);
  if (!pose.translation().allFinite() || !rot.coeffs().allFinite() ||
      std::abs(rot.norm() - 1.0) > 0.01)
    throw std::runtime_error("Invalid odometry pose");
  pose.linear() = rot.normalized().toRotationMatrix();
  return pose;
}

void unpack_cloud(const Points& cloud, Frame& frame, bool imu_is_body) {
  const bool local = cloud.header.frame_id == "imu" && imu_is_body;
  if (!local && cloud.header.frame_id != "world")
    throw std::runtime_error("Expected world cloud or explicitly body-aligned imu cloud");
  const uint64_t count = uint64_t(cloud.width) * cloud.height;
  if (count > 1000000 || uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
      uint64_t(cloud.row_step) * cloud.height != cloud.data.size())
    throw std::runtime_error("Invalid PointCloud2 dimensions or too many points");
  frame.points_world.clear();  // reuse capacity, never append a previous frame
  if (!count) return;

  std::array<const Field*, 3> xyz{};
  for (const auto& field : cloud.fields) {
    const auto i = std::string("xyz").find(field.name);
    if (field.name.size() != 1 || i == std::string::npos) continue;
    const unsigned bytes = field.datatype == Field::FLOAT32 ? 4 :
                           field.datatype == Field::FLOAT64 ? 8 : 0;
    if (xyz[i] || field.count != 1 || !bytes || uint64_t(field.offset) + bytes > cloud.point_step)
      throw std::runtime_error("Invalid PointCloud2 coordinate field");
    xyz[i] = &field;
  }
  if (!xyz[0] || !xyz[1] || !xyz[2])
    throw std::runtime_error("Missing PointCloud2 x, y or z");
  const uint16_t one = 1;
  const bool host_big = *reinterpret_cast<const uint8_t*>(&one) == 0;
  const bool swap = host_big != bool(cloud.is_bigendian);
  frame.points_world.reserve(count);
  // Common PointCloud2 layout. One fixed-size memcpy, including for unaligned rows.
  const bool packed = !swap && xyz[0]->datatype == Field::FLOAT32 &&
      xyz[1]->datatype == Field::FLOAT32 && xyz[2]->datatype == Field::FLOAT32 &&
      xyz[1]->offset == xyz[0]->offset + 4 && xyz[2]->offset == xyz[0]->offset + 8;
  if (packed) {
    for (size_t row = 0; row < cloud.height; ++row) {
      const auto* start = cloud.data.data() + row * cloud.row_step + xyz[0]->offset;
      for (size_t col = 0; col < cloud.width; ++col) {
        float raw[3];
        std::memcpy(raw, start + col * cloud.point_step, sizeof(raw));
        Vec p(raw[0], raw[1], raw[2]);
        if (!p.allFinite()) continue;
        if (local) p = frame.world_from_body * p;
        frame.points_world.push_back(p);
      }
    }
    return;
  }
  for (size_t row = 0; row < cloud.height; ++row) {
    const auto* start = cloud.data.data() + row * cloud.row_step;
    for (size_t col = 0; col < cloud.width; ++col) {
      Vec p;
      for (size_t i = 0; i < xyz.size(); ++i) {
        const auto* src = start + col * cloud.point_step + xyz[i]->offset;
        p[i] = xyz[i]->datatype == Field::FLOAT32 ? scalar<float>(src, swap)
                                                 : scalar<double>(src, swap);
      }
      if (!p.allFinite()) continue;
      if (local) p = frame.world_from_body * p;
      frame.points_world.push_back(p);
    }
  }
}

cv::Mat read_bgr_view(const Image& image, const Camera& camera) {
  if ((image.encoding != "bgr8" && image.encoding != "rgb8") ||
      camera.width <= 0 || camera.height <= 0 || image.width != unsigned(camera.width) ||
      image.height != unsigned(camera.height) || image.step < uint64_t(image.width) * 3 ||
      image.data.size() != uint64_t(image.height) * image.step)
    throw std::runtime_error("Expected calibrated-size bgr8 or rgb8 image");
  // OpenCV's external buffer constructor lacks a const overload. Only read
  // this view while the caller holds the message, including any row padding.
  cv::Mat src(camera.height, camera.width, CV_8UC3,
              const_cast<uint8_t*>(image.data.data()), image.step);
  if (image.encoding == "bgr8") return src;
  cv::Mat converted;
  cv::cvtColor(src, converted, cv::COLOR_RGB2BGR);
  return converted;
}

cv::Mat bgr_image(const Image& image, const Camera& camera) {
  auto bgr = read_bgr_view(image, camera);
  return image.encoding == "bgr8" ? bgr.clone() : bgr;
}

}  // namespace line_approach
