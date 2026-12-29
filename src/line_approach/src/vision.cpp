#include "line_approach/types.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace line_approach {
namespace {

// Coordinates relative to the robot top in the horizontal plane of the wire.
// x is along the lidar tangent and y left of it. Keep at most one vote per scan.
struct Sample {
  double x, y;
  int scan;
};

struct Peak {
  double slope = 0, offset = 0, score = 0;
};

constexpr double kSearch = 0.55;  // deliberately wider than the consistency gate
constexpr double kSlope = 0.50;

// Coarse Hough search. A weak proximity preference associates the target among
// parallel wires. No lidar pseudo-measurements enter the subsequent line fit.
Peak vote(const std::vector<Sample>& samples, double prior, double bin) {
  constexpr int n = 80;  // +/- 0.64 m or wider at the minimum bin size
  std::vector<Peak> peaks;
  for (int step = -32; step <= 32; ++step) {
    const double m = kSlope * step / 32;
    std::array<int, 2 * n + 1> votes{}, last{};
    for (const auto& p : samples) {
      const double delta = p.y - m * p.x - prior;
      if (std::abs(delta) > kSearch + bin) continue;
      const int i = n + static_cast<int>(std::round(delta / bin));
      for (int j = i - 1; j <= i + 1; ++j) {
        if (last[j] == p.scan + 1) continue;
        last[j] = p.scan + 1;
        ++votes[j];
      }
    }
    for (int i = 1; i < 2 * n; ++i) {
      if (votes[i] < 8 || votes[i] < votes[i - 1] || votes[i] < votes[i + 1]) continue;
      const double d = (i - n) * bin;
      if (std::abs(d) <= kSearch)
        peaks.push_back({m, prior + d, votes[i] / (1 + std::abs(d) + 0.5 * std::abs(m))});
    }
  }
  Peak best;
  for (const auto& p : peaks)
    if (p.score > best.score) best = p;
  for (const auto& p : peaks) {
    if (p.score > 0.94 * best.score &&
        (std::abs(p.offset - best.offset) > std::max(0.075, 4 * bin) ||
         std::abs(p.slope - best.slope) > 0.14))
      return {};  // two plausible image lines, no independent confirmation
  }
  return best;
}

// Refit the centre, not a Canny edge. A crossing or a thick conductor must
// not contribute several observations for one sampled row or column.
Vision refine(const std::vector<Sample>& samples, Peak p, double bin,
              int scans, double yaw) {
  if (p.score <= 0) return {};
  int count = 0;
  for (double scale : {2.5, 1.5, 1.0}) {
    count = 0;
    double sx = 0, sy = 0, xx = 0, xy = 0;
    for (std::size_t i = 0; i < samples.size();) {
      const int scan = samples[i].scan;
      double distance = scale * bin;
      const Sample* best = nullptr;
      do {
        const auto& s = samples[i++];
        const double d = std::abs(s.y - p.slope * s.x - p.offset);
        if (d < distance) {
          best = &s;
          distance = d;
        }
      } while (i < samples.size() && samples[i].scan == scan);
      if (!best) continue;
      ++count;
      sx += best->x;
      sy += best->y;
      xx += best->x * best->x;
      xy += best->x * best->y;
    }
    if (count < 12 || count * 3 < scans) return {};
    const double variance = xx - sx * sx / count;
    if (variance < count * 0.005) return {};
    p.slope = (xy - sx * sy / count) / variance;
    p.offset = (sy - p.slope * sx) / count;
  }
  if (std::abs(p.slope) > kSlope || !std::isfinite(p.offset)) return {};
  return {true, p.offset / std::hypot(1.0, p.slope), yaw + std::atan(p.slope), count};
}

}  // namespace

Vision detect_image(const Frame& frame, const Wire& lidar, const Config& cfg) {
  const auto& c = cfg.camera;
  const auto& image = frame.bgr;
  if (!cfg.enable_vision || image.empty() || image.type() != CV_8UC3 ||
      image.cols != c.width || image.rows != c.height ||
      c.width < 64 || c.height < 64 || c.width > 4096 || c.height > 4096 ||
      !(c.fx > 0 && c.fy > 0) || !std::isfinite(c.fx + c.fy + c.cx + c.cy) ||
      !std::isfinite(lidar.yaw) || !lidar.foot_world.allFinite())
    return {};

  const Pose camera = frame.world_from_body * c.body_from_camera;
  const Vec top = frame.world_from_body * cfg.robot_top_body;
  const Vec to_wire = lidar.foot_world - camera.translation();
  const Vec t(std::cos(lidar.yaw), std::sin(lidar.yaw), 0);
  const Vec left(-t.y(), t.x(), 0);
  const double prior = left.dot(lidar.foot_world - top);
  const double h = to_wire.z();
  if (!camera.matrix().allFinite() || !std::isfinite(prior) || !(h > 0.05)) return {};

  // Image normal of the plane containing the optical centre and model line.
  const Vec plane = camera.linear().transpose() * to_wire.cross(t);
  const bool rows = std::abs(plane.x() / c.fx) >= std::abs(plane.y() / c.fy);
  const int length = rows ? image.cols : image.rows;
  const int extent = rows ? image.rows : image.cols;
  const int stride = std::max(1, extent / 96);
  const double pixel_m = h / std::min(c.fx, c.fy);
  const double bin = std::clamp(3 * pixel_m, 0.008, 0.028);
  const int radius = static_cast<int>(std::clamp(0.06 / pixel_m, 12.0, 26.0));
  std::vector<int> grey(length);
  std::vector<Sample> samples;
  samples.reserve(2 * (extent / stride + 1));
  int scans = 0;
  for (int r = stride / 2; r < extent; r += stride, ++scans) {
    const auto* pixels = rows ? image.ptr(r) : image.ptr(0) + 3 * r;
    const std::size_t pitch = rows ? 3 : image.step[0];
    for (int i = 0; i < length; ++i) {
      const auto* bgr = pixels + pitch * i;
      grey[i] = (bgr[0] + 2 * bgr[1] + bgr[2]) / 4;
    }
    // Two-sided contrast rejects sky gradients and isolated step edges.
    const auto dark = [&](int i) {
      const int l = std::max(grey[i - radius], grey[i - radius / 2]);
      const int rgt = std::max(grey[i + radius], grey[i + radius / 2]);
      return std::min(l, rgt) - grey[i] > 24;
    };
    const auto start = samples.size();
    for (int i = radius; i < length - radius;) {
      if (!dark(i)) {
        ++i;
        continue;
      }
      const int first = i;
      while (i < length - radius && dark(i)) ++i;
      if (i - first > radius) continue;
      const double mid = 0.5 * (first + i - 1);
      const double u = rows ? mid : r, v = rows ? r : mid;
      const Vec ray = camera.linear() * Vec((u - c.cx) / c.fx, (v - c.cy) / c.fy, 1);
      if (!(ray.z() > 0.2)) continue;
      // A locally horizontal tangent is assumed. Only the depth comes from lidar.
      const Vec q = camera.translation() - top + ray * (h / ray.z());
      const double x = t.dot(q), y = left.dot(q);
      if (!q.allFinite() || std::abs(x) > cfg.roi_along ||
          std::abs(y - prior) > kSearch + kSlope * std::abs(x)) continue;
      samples.push_back({x, y, scans});
      if (samples.size() - start > 8) {
        samples.resize(start);  // reject excessively textured scans, bound work
        break;
      }
    }
  }
  if (samples.size() < 12) return {};
  return refine(samples, vote(samples, prior, bin), bin, scans, lidar.yaw);
}

}  // namespace line_approach
