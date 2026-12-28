#include "line_approach/bag.hpp"

#include <nav_msgs/Odometry.h>
#include <opencv2/imgproc.hpp>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>

namespace line_approach {
namespace {

using Image = sensor_msgs::Image;
using Odom = nav_msgs::Odometry;
using Points = sensor_msgs::PointCloud2;
using Field = sensor_msgs::PointField;

template <class Msg>
typename Msg::ConstPtr decode(const rosbag::MessageInstance& record) {
  if (!record.isType<Msg>() || record.size() > 64u * 1024 * 1024)
    throw std::runtime_error("Wrong message type or oversized record on " + record.getTopic());
  return record.instantiate<Msg>();
}

// Each cursor retains at most the two samples bracketing the cloud header time.
// Separate views avoid treating bag write time (affected by transport) as sensor time.
template <class Msg>
class Samples {
 public:
  Samples(const rosbag::Bag& bag, const std::string& topic)
      : view_(bag, rosbag::TopicQuery(topic)), it_(view_.begin()) {}

  typename Msg::ConstPtr nearest(const ros::Time& t, double max_skew) {
    while (!after_ || after_->header.stamp < t) {
      if (after_) before_ = after_;
      if (it_ == view_.end()) {
        after_.reset();
        break;
      }
      after_ = decode<Msg>(*it_);
      if (before_ && after_->header.stamp < before_->header.stamp)
        throw std::runtime_error("Time went backwards on " + it_->getTopic());
      ++it_;
    }
    auto distance = [&](const typename Msg::ConstPtr& p) {
      if (!p) return std::numeric_limits<double>::infinity();
      const auto a = t.toNSec(), b = p->header.stamp.toNSec();
      return static_cast<double>(a > b ? a - b : b - a) / 1e9;
    };
    const auto& sample = distance(before_) <= distance(after_) ? before_ : after_;
    return distance(sample) <= max_skew ? sample : nullptr;
  }

 private:
  rosbag::View view_;
  rosbag::View::iterator it_;
  typename Msg::ConstPtr before_, after_;
};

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

template <class T>
T scalar(const uint8_t* src, bool swap) {
  T value;
  auto* dest = reinterpret_cast<uint8_t*>(&value);
  if (swap) std::reverse_copy(src, src + sizeof(T), dest);
  else std::memcpy(dest, src, sizeof(T));
  return value;
}

void unpack_cloud(const Points& cloud, Frame& frame, bool imu_is_body) {
  const bool local = cloud.header.frame_id == "imu" && imu_is_body;
  if (!local && cloud.header.frame_id != "world")
    throw std::runtime_error("Expected world cloud or explicitly body-aligned imu cloud");
  const uint64_t count = uint64_t(cloud.width) * cloud.height;
  if (count > 1000000 || uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
      uint64_t(cloud.row_step) * cloud.height != cloud.data.size())
    throw std::runtime_error("Invalid PointCloud2 dimensions or too many points");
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

cv::Mat bgr_image(const Image& image, const Camera& camera) {
  if ((image.encoding != "bgr8" && image.encoding != "rgb8") ||
      camera.width <= 0 || camera.height <= 0 || image.width != unsigned(camera.width) ||
      image.height != unsigned(camera.height) || image.step < uint64_t(image.width) * 3 ||
      image.data.size() != uint64_t(image.height) * image.step)
    throw std::runtime_error("Expected calibrated-size bgr8 or rgb8 image");
  cv::Mat bgr(camera.height, camera.width, CV_8UC3);
  for (size_t row = 0; row < image.height; ++row)
    std::memcpy(bgr.ptr(row), image.data.data() + row * image.step, image.width * 3);
  if (image.encoding == "rgb8") cv::cvtColor(bgr, bgr, cv::COLOR_RGB2BGR);
  return bgr;
}

}  // namespace

void read_bag(const std::string& path, const Config& cfg, const BagOptions& options,
              const std::function<void(const Frame&)>& emit) {
  if (!std::isfinite(cfg.max_skew) || cfg.max_skew < 0)
    throw std::invalid_argument("Invalid maximum sensor time skew");
  rosbag::Bag bag(path, rosbag::bagmode::Read);
  rosbag::View clouds(bag, rosbag::TopicQuery(options.cloud_topic));
  Samples<Odom> odometry(bag, options.odom_topic);
  Samples<Image> images(bag, cfg.enable_vision ? options.image_topic : "");
  if (!clouds.size()) throw std::runtime_error("No clouds on " + options.cloud_topic);
  size_t skipped = 0, emitted = 0;
  ros::Time last;
  for (const auto& record : clouds) {
    const auto cloud = decode<Points>(record);
    const auto t = cloud->header.stamp;
    if ((skipped || emitted) && t <= last)
      throw std::runtime_error("Cloud timestamps must be strictly increasing");
    last = t;
    const auto odom = odometry.nearest(t, cfg.max_skew);
    if (!odom) {
      ++skipped;
      continue;
    }
    Frame frame;
    frame.stamp = t.toSec();
    frame.world_from_body = body_pose(*odom, options.imu_is_body);
    unpack_cloud(*cloud, frame, options.imu_is_body);
    if (cfg.enable_vision) {
      if (const auto image = images.nearest(t, cfg.max_skew)) {
        frame.bgr = bgr_image(*image, cfg.camera);
        frame.image_stamp = image->header.stamp.toSec();
      }
    }
    emit(frame);
    ++emitted;
  }
  if (skipped) std::cerr << "Skipped clouds without fresh odometry: " << skipped << '\n';
  if (!emitted) throw std::runtime_error("No cloud matched odometry on " + options.odom_topic);
}

}  // namespace line_approach
