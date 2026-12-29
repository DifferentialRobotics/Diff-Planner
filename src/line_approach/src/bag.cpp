#include "line_approach/bag.hpp"
#include "line_approach/ros_convert.hpp"

#include <nav_msgs/Odometry.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace line_approach {
namespace {

using Image = sensor_msgs::Image;
using Odom = nav_msgs::Odometry;
using Points = sensor_msgs::PointCloud2;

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
