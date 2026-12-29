#include "line_approach/types.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <random>

namespace line_approach {
namespace {

// Local x follows the rough span direction. Local y points left, z up.
struct Point { double x, y, z; };
using Points = std::vector<Point>;
struct Strip { double m, b, z; int votes; };
constexpr double height_bin = 0.45;
constexpr std::size_t max_points = 20000;
constexpr int cell_cap = 4;

// Overlapping Hough cells in (slope, offset, height). Voting for support
// on BOTH sides of the overhead blind cone suppresses dense vertical poles.
// A bin counts at most cell_cap returns per longitudinal cell, for the same reason.
std::vector<Strip> vote(Points pts, const Config& cfg) {
  const double limit = std::tan(cfg.prior_yaw_gate);
  const double dy = 2.5 * cfg.inlier_m;
  const double bound = cfg.roi_cross + cfg.roi_along * limit;
  if (!std::isfinite(dy) || !(2 * bound / dy <= 2048) ||
      cfg.roi_above / height_bin > 128) return {};
  const int ny = 2 + int(2 * bound / dy);
  const int nz = 2 + int(cfg.roi_above / height_bin);
  const int steps = std::clamp(int(std::ceil(4 * limit * cfg.roi_along / dy)), 1, 128);
  // x cells, height bins and side are independent of the candidate slope.
  // Reject geometries whose x grid cannot be indexed safely.
  if (!(2 * cfg.roi_along / dy < 2147483647.0)) return {};
  std::sort(pts.begin(), pts.end(), [](const Point& a, const Point& b) { return a.x < b.x; });
  struct VotePoint { double x, y; int cell, height; };
  std::vector<VotePoint> samples;
  samples.reserve(pts.size());
  int low = nz, high = 0;
  for (const auto& p : pts) {
    const int k = int(p.z / height_bin);
    low = std::min(low, k);
    high = std::max(high, k);
    samples.push_back({p.x, p.y, int((p.x + cfg.roi_along) / dy), k});
  }
  // One empty border above and below is enough for all 2x2 sums.
  const int stride = high - low + 2;
  struct Bin { int left = 0, right = 0, last = -1, same = 0; };
  std::vector<Bin> grid(ny * stride);
  std::vector<Strip> peaks;
  const auto more_votes = [](const Strip& a, const Strip& b) { return a.votes > b.votes; };
  for (int i = 0; i <= steps; ++i) {
    const double m = limit * (2.0 * i / steps - 1);
    std::fill(grid.begin(), grid.end(), Bin{});
    int first_col = ny, last_col = 0;
    for (const auto& p : samples) {
      const int j = std::clamp(int((p.y - m * p.x + bound) / dy), 0, ny - 2);
      first_col = std::min(first_col, j);
      last_col = std::max(last_col, j);
      auto& bin = grid[j * stride + p.height - low];
      if (bin.last != p.cell) {
        bin.last = p.cell;
        bin.same = 0;
      }
      if (++bin.same > cell_cap) continue;
      ++(p.x < 0 ? bin.left : bin.right);
    }
    const auto first = peaks.size();
    for (int j = std::max(1, first_col); j <= last_col + 1; ++j) {
      for (int k = std::max(1, low); k <= high + 1; ++k) {
        const auto* b = &grid[j * stride + k - low];
        const int left = b[0].left + b[-stride].left +
                         (k > low ? b[-1].left + b[-stride-1].left : 0);
        const int right = b[0].right + b[-stride].right +
                          (k > low ? b[-1].right + b[-stride-1].right : 0);
        if (std::min(left, right) < 3 || left + right < cfg.min_inliers) continue;
        peaks.push_back({m, j * dy - bound, k * height_bin,
                         4 * std::min(left, right) + left + right});
      }
    }
    // Limit storage for dense backgrounds before cross-slope suppression.
    if (peaks.size() > first + 64) {
      std::nth_element(peaks.begin() + first, peaks.begin() + first + 64,
                       peaks.end(), more_votes);
      peaks.resize(first + 64);
    }
  }
  std::sort(peaks.begin(), peaks.end(), more_votes);
  std::vector<Strip> selected;
  for (const auto& s : peaks) {
    const auto nearby = [&](const Strip& t) {
      return std::abs(t.z - s.z) < 1.1 * height_bin &&
             std::abs(t.b - s.b) + cfg.roi_along * std::abs(t.m - s.m) < 2 * dy;
    };
    if (std::none_of(selected.begin(), selected.end(), nearby)) selected.push_back(s);
    if (selected.size() == 32) break;
  }
  return selected;
}

// Horizontal line y = m*x + b, short-span sag approximation z = h + x*(d + q*x).
struct Model {
  double m = 0, b = 0, h = 0, d = 0, q = 0;
  double z(double x) const { return h + x * (d + q * x); }
  double residual2(const Point& p) const {
    const double dy = p.y - m * p.x - b, dz = p.z - z(p.x);
    return dy * dy / (1 + m * m) + dz * dz;
  }
};

// Reject isolated returns inside each narrow Hough strip. Transverse arms
// have many returns at the same x, so those cannot support each other.
Points supported(Points pts, double slope, double radius) {
  std::sort(pts.begin(), pts.end(), [](Point a, Point b) { return a.x < b.x; });
  std::size_t first = 0, after = 0;
  // Use a separate output: points already tested are still neighbours.
  Points keep;
  keep.reserve(pts.size());
  for (const auto& p : pts) {
    while (p.x - pts[first].x > 0.85) ++first;
    // Skip a whole dense transverse cluster at once. Both cursors move only forward.
    while (after < pts.size() && pts[after].x - p.x < 0.07) ++after;
    int count = 0;
    for (std::size_t i = first; i < pts.size(); ++i) {
      const auto& o = pts[i];
      const double dx = o.x - p.x;
      if (dx > 0.85) break;
      if (std::abs(dx) < 0.07) {
        i = after - 1;  // next iteration starts at the first possible right neighbour
        continue;
      }
      if (std::abs(o.y - p.y - slope * dx) > 1.4 * radius ||
          std::abs(o.z - p.z) > radius + 0.23 * std::abs(dx)) continue;
      if (++count == 2) {
        keep.push_back(p);
        break;
      }
    }
  }
  return keep;
}

// Three distinct longitudinal samples constrain a sagging span. Limit trials
// per strip and keep the seed fixed for reproducible offline evaluation.
// Samples are drawn per longitudinal cell and each cell scores at most cell_cap returns:
// a dense crossarm fills few cells, so it cannot outvote a sparse wire spanning many.
bool consensus(const Points& pts, const Config& cfg, Model& model) {
  const double width = 2.5 * cfg.inlier_m;
  // supported() sorts by x and removal preserves order. Store index ranges
  // instead of allocating and copying a vector for every occupied cell.
  struct Range { std::size_t first, end; };
  std::vector<Range> cells;
  cells.reserve(pts.size());
  const double last = std::floor(2 * cfg.roi_along / width);
  double previous = -1;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const double cell = std::min(last, std::floor((pts[i].x + cfg.roi_along) / width));
    if (cell != previous) cells.push_back({i, i});
    cells.back().end = i + 1;
    previous = cell;
  }
  std::mt19937 rng(712381);
  const auto draw = [&]() -> Point {
    const auto& c = cells[rng() % cells.size()];
    return pts[c.first + rng() % (c.end - c.first)];
  };
  const double radius2 = std::pow(1.5 * cfg.inlier_m, 2);
  double best = 0;
  for (int trial = 0; trial < 240; ++trial) {
    Point a = draw(), b = draw(), c = draw();
    if (a.x > b.x) std::swap(a, b);
    if (b.x > c.x) std::swap(b, c);
    if (a.x > b.x) std::swap(a, b);
    if (a.x >= 0 || c.x <= 0 || b.x - a.x < 0.12 || c.x - b.x < 0.12 ||
        c.x - a.x < 0.5 * cfg.min_span) continue;
    Model t;
    t.m = (c.y - a.y) / (c.x - a.x);
    t.b = a.y - t.m * a.x;
    const double ab = (b.z - a.z) / (b.x - a.x);
    const double bc = (c.z - b.z) / (c.x - b.x);
    t.q = (bc - ab) / (c.x - a.x);
    t.d = ab - t.q * (a.x + b.x);
    t.h = a.z - a.x * (t.d + t.q * a.x);
    if (t.q < -0.025 || t.q > 0.08 || std::abs(t.d) > 0.35) continue;
    double score = 0;
    for (const auto& cell : cells) {
      std::array<double, cell_cap> top{};  // descending
      for (std::size_t i = cell.first; i < cell.end; ++i) {
        double v = 1.0 - t.residual2(pts[i]) / radius2;
        if (v <= top.back()) continue;
        for (auto& kept : top)
          if (v > kept) std::swap(v, kept);
      }
      for (double v : top) score += v;
    }
    if (score > best) {
      best = score;
      model = t;
    }
  }
  return best > 0;
}

bool refine(const Points& pts, const Config& cfg, double radius, Model& model) {
  // Scale x to [-1,1] before fitting. The height at the foot must be
  // observable even if two tight point clusters span a large distance.
  const double scale = cfg.roi_along;
  Eigen::Matrix3d normal = Eigen::Matrix3d::Zero();
  Vec rhs_z = Vec::Zero();
  Eigen::Vector2d rhs_y = Eigen::Vector2d::Zero();
  for (const auto& p : pts) {
    if (model.residual2(p) > radius * radius) continue;
    const double u = p.x / scale;
    const Vec v(1, u, u * u);
    normal.noalias() += v * v.transpose();
    rhs_z += p.z * v;
    rhs_y += p.y * v.head<2>();
  }
  if (normal(0, 0) < cfg.min_inliers) return false;
  const Eigen::LDLT<Eigen::Matrix3d> fit(normal);
  if (fit.info() != Eigen::Success || fit.vectorD().minCoeff() < 1e-7) return false;
  const auto linear = normal.topLeftCorner<2, 2>().ldlt();
  const Eigen::Vector2d y = linear.solve(rhs_y);
  Vec z = fit.solve(rhs_z);
  if (z[2] < 0) {
    // Nonnegative curvature constraint, with free longitudinal slope.
    z.head<2>() = linear.solve(rhs_z.head<2>());
    z[2] = 0;
  }
  model = {y[1] / scale, y[0], z[0], z[1] / scale, z[2] / (scale * scale)};
  const double u = -model.m * model.b / (1 + model.m * model.m) / scale;
  const Vec basis(1, u, u * u);
  return basis.dot(fit.solve(basis)) < 2.25;
}

bool describe(const Points& pts, const Config& cfg, const Model& t,
              const Vec& top, const Vec& along, const Vec& left, Wire& wire) {
  const double yaw_delta = std::atan(t.m);
  const double norm = std::hypot(1.0, t.m);
  const double x = -t.b * t.m / (norm * norm);
  const double height = t.z(x);
  if (!(height > 0 && height <= cfg.roi_above && std::abs(yaw_delta) <= cfg.prior_yaw_gate &&
        std::abs(t.d + 2 * t.q * x) < 0.25 && t.q <= 0.05)) return false;
  int count = 0;
  std::array<int, 256> cells{};
  int support[2]{}, sum_squares[2]{};
  double min_s = 0, max_s = 0, error = 0;
  for (const auto& p : pts) {
    const double r2 = t.residual2(p);
    if (r2 > cfg.inlier_m * cfg.inlier_m) continue;
    const double s = (p.x - x) * norm;
    min_s = std::min(min_s, s);
    max_s = std::max(max_s, s);
    // A dense pole can inflate the inlier count at a single abscissa.
    // Require independent longitudinal cells on each visible half-span.
    if (std::abs(s) > 0.2 * cfg.min_span) {
      const int side = s < 0;
      ++support[side];
      const double cell = std::abs(s) / (2.5 * cfg.inlier_m);
      auto& hits = cells[128 * side + std::size_t(std::min(127.0, cell))];
      sum_squares[side] += 2 * hits + 1;
      ++hits;
    }
    error += r2;
    ++count;
  }
  if (count < cfg.min_inliers || max_s - min_s < cfg.min_span) return false;
  for (int side : {0, 1}) {
    // Effective number of cells = (sum hits)^2 / sum(hits^2).
    const int n = support[side];
    if (n < std::max(3.0, cfg.min_side_fraction * count) || n * n < 3 * sum_squares[side]) return false;
  }
  const double rms = std::sqrt(error / count);
  if (rms > 0.60 * cfg.inlier_m) return false;
  wire = {top + x * along + (t.m * x + t.b) * left + height * Vec::UnitZ(),
          cfg.prior_yaw + yaw_delta, t.q / (norm * norm), (t.d + 2 * t.q * x) / norm, max_s - min_s, count, rms};
  return true;
}

}  // namespace

std::vector<Wire> extract_wires(const Cloud& world, const Vec& top, const Config& cfg,
                                const Wire* previous) {
  if (!top.allFinite() || !std::isfinite(cfg.prior_yaw) ||
      !(cfg.prior_yaw_gate > 0 && cfg.prior_yaw_gate < pi / 2) ||
      !(cfg.inlier_m > 0 && std::isfinite(cfg.inlier_m)) || cfg.min_inliers < 6 ||
      !(cfg.roi_along > 0 && cfg.roi_above > 0 && cfg.roi_cross > 0 && cfg.min_span > 0))
    return {};
  const Vec along(std::cos(cfg.prior_yaw), std::sin(cfg.prior_yaw), 0);
  const Vec left(-along.y(), along.x(), 0);
  Points roi;
  roi.reserve(std::min(world.size(), max_points));
  for (const auto& point : world) {
    const Vec d = point - top;
    if (!(d.z() > 0 && d.z() <= cfg.roi_above) || !d.allFinite()) continue;
    const Point p{along.dot(d), left.dot(d), d.z()};
    if (std::abs(p.x) > cfg.roi_along || std::abs(p.y) > cfg.roi_cross) continue;
    // Never silently truncate a scene, which could discard competing wires.
    if (roi.size() >= max_points) return {};
    roi.push_back(p);
  }
  const auto minimum = static_cast<std::size_t>(cfg.min_inliers);
  if (roi.size() < minimum) return {};
  // A slanted hypothesis can join one half of each of two parallel wires.
  // Compare fitted evidence across strips before assigning returns globally.
  struct Proposal { Model model; double score; };
  std::vector<Proposal> proposals;
  const double turn = previous ? std::remainder(previous->yaw - cfg.prior_yaw, 2 * pi) : 0;
  if (previous && std::abs(turn) < pi / 2) {
    const Vec d = previous->foot_world - top;
    const double x = along.dot(d), m = std::tan(turn), norm = std::hypot(1.0, m);
    const double q = previous->sag * norm * norm, slope = previous->slope * norm;
    Model t{m, left.dot(d) - m * x, d.z() - x * (slope - q * x), slope - 2 * q * x, q};
    Wire wire;
    if (refine(roi, cfg, 1.5 * cfg.inlier_m, t) && refine(roi, cfg, cfg.inlier_m, t) &&
        describe(roi, cfg, t, top, along, left, wire))
      proposals.push_back({t, wire.inliers * (1 - wire.rms / cfg.inlier_m)});
  }
  Points local;
  for (const auto& s : vote(roi, cfg)) {
    local.clear();
    for (const auto& p : roi) {
      if (std::abs(p.y - s.m * p.x - s.b) < 4 * cfg.inlier_m &&
          std::abs(p.z - s.z) < 1.5 * height_bin) local.push_back(p);
    }
    local = supported(std::move(local), s.m, cfg.inlier_m);
    // Several lines at different heights can share the same horizontal trace.
    while (local.size() >= minimum) {
      Model t;
      Wire wire;
      if (!consensus(local, cfg, t) || !refine(local, cfg, 1.5 * cfg.inlier_m, t) ||
          !refine(local, cfg, cfg.inlier_m, t) ||
          !describe(local, cfg, t, top, along, left, wire)) break;
      proposals.push_back({t, wire.inliers * (1 - wire.rms / cfg.inlier_m)});
      if (proposals.size() > 256) return {};
      const auto consumed = [&](const Point& p) {
        return t.residual2(p) <= 1.44 * cfg.inlier_m * cfg.inlier_m;
      };
      local.erase(std::remove_if(local.begin(), local.end(), consumed), local.end());
    }
  }
  std::stable_sort(proposals.begin(), proposals.end(),
                   [](const Proposal& a, const Proposal& b) { return a.score > b.score; });
  std::vector<Wire> wires;
  for (auto& proposal : proposals) {
    Model& t = proposal.model;
    Wire wire;
    if (!refine(roi, cfg, cfg.inlier_m, t) ||
        !describe(roi, cfg, t, top, along, left, wire)) continue;
    wires.push_back(wire);
    if (wires.size() > 16) return {};
    roi.erase(std::remove_if(roi.begin(), roi.end(), [&](const Point& p) {
      return t.residual2(p) <= 1.44 * cfg.inlier_m * cfg.inlier_m;
    }), roi.end());
  }
  return wires;
}

}  // namespace line_approach
