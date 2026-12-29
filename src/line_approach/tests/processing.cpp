// Pure in-memory checks. No node, transport, bag, vehicle model or controller loop.
#include "line_approach/ros_convert.hpp"
#include "line_approach/perception.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <iostream>
#include <stdexcept>

using namespace line_approach;
using Image = sensor_msgs::Image;
using Points = sensor_msgs::PointCloud2;
using Field = sensor_msgs::PointField;

#ifdef LINE_COMPARE_BASELINE
namespace line_approach {
Vision baseline_detect(const Frame&, const Wire&, const Config&);
std::vector<Wire> baseline_extract(const Cloud&, const Vec&, const Config&, const Wire*);
void baseline_unpack(const Points&, Frame&, bool);
cv::Mat baseline_image(const Image&, const Camera&);
}
#endif

namespace {
void check(bool ok, const char* msg) {
  if (!ok) throw std::runtime_error(msg);
}

template<class F> void rejects(F f) {
  try { f(); } catch (const std::runtime_error&) { return; }
  throw std::runtime_error("invalid input accepted");
}

Points buffer(int width, int height) {
  Points p;
  p.header.frame_id = "world";
  p.width = width;
  p.height = height;
  p.point_step = 20;
  p.row_step = width * p.point_step + 3;  // deliberately unaligned
  p.data.resize(height * p.row_step);
  for (int i = 0; i < 3; ++i) {
    Field f;
    f.name = std::string(1, "xyz"[i]);
    f.offset = 4 + 4 * i;
    f.datatype = Field::FLOAT32;
    f.count = 1;
    p.fields.push_back(f);
  }
  for (int r = 0; r < height; ++r) {
    for (int c = 0; c < width; ++c) {
      const float raw[3] = {float(c), float(r), c == 0 ? std::nanf("") : 3.5f};
      std::memcpy(p.data.data() + r * p.row_step + c * p.point_step + 4, raw, sizeof(raw));
    }
  }
  return p;
}

void conversion() {
  Frame f;
  auto p = buffer(5, 3);
  unpack_cloud(p, f, false);
  check(f.points_world.size() == 12 && f.points_world.back() == Vec(4, 2, 3.5), "packed rows");
  const auto* storage = f.points_world.data();
  p.header.frame_id = "imu";
  f.world_from_body.translation() = Vec(1, 2, 3);
  unpack_cloud(p, f, true);
  check(f.points_world.size() == 12 && f.points_world.data() == storage &&
        f.points_world.back() == Vec(5, 4, 6.5), "local transform and reuse");
  // Field order and byte order must not affect the decoded points.
  std::reverse(p.fields.begin(), p.fields.end());
  for (unsigned r = 0; r < p.height; ++r)
    for (unsigned c = 0; c < p.width; ++c)
      for (const auto& field : p.fields) {
        auto* q = p.data.data() + r * p.row_step + c * p.point_step + field.offset;
        std::reverse(q, q + 4);
      }
  p.is_bigendian = true;
  unpack_cloud(p, f, true);
  check(f.points_world.size() == 12 && f.points_world.back() == Vec(5, 4, 6.5), "swapped rows");
  p.data.pop_back();
  rejects([&] { unpack_cloud(p, f, true); });
  p = buffer(0, 0);
  unpack_cloud(p, f, false);
  check(f.points_world.empty(), "empty input must not reuse old points");

  Image im;
  Camera cam;
  cam.width = im.width = 64;
  cam.height = im.height = 64;
  im.step = 3 * im.width + 7;
  im.data.resize(im.height * im.step);
  im.data[im.step] = 11;
  im.encoding = "bgr8";
  const auto view = read_bgr_view(im, cam);
  const auto owned = bgr_image(im, cam);
  check(view.data == im.data.data() && owned.data != view.data && view.ptr(1)[0] == 11 &&
        cv::norm(view, owned, cv::NORM_INF) == 0, "BGR stride and ownership");
  im.encoding = "rgb8";
  const auto rgb = read_bgr_view(im, cam);
  check(rgb.ptr(1)[2] == 11 && rgb.ptr(1)[0] == 0 && im.data[im.step] == 11, "RGB conversion");
  // A strided image and its packed clone must give identical row/column reads.
  Config cfg;
  cfg.camera = cam;
  cfg.camera.fx = cfg.camera.fy = 90;
  cfg.camera.cx = cfg.camera.cy = 31.5;
  Wire axis{};
  axis.foot_world = Vec(0, 0, 1.5);
  Frame input;
  for (int direction = 0; direction < 2; ++direction) {
    axis.yaw = direction * pi / 2;
    std::fill(im.data.begin(), im.data.end(), 210);
    for (unsigned i = 0; i < im.width; ++i)
      for (unsigned j = 30; j < 34; ++j) {
        const auto start = (direction ? j : i) * im.step + (direction ? i : j) * 3;
        std::fill_n(im.data.begin() + start, 3, 20);
      }
    im.encoding = "bgr8";
    input.bgr = read_bgr_view(im, cam);
    const auto x = detect_image(input, axis, cfg);
    input.bgr = bgr_image(im, cam);
    const auto y = detect_image(input, axis, cfg);
    check(x.found && y.found && x.yaw == y.yaw && x.lateral == y.lateral &&
          x.support == y.support, "strided and packed scans");
  }
  im.data.pop_back();
  rejects([&] { read_bgr_view(im, cam); });
}

Cloud array_data(int n, int variant) {
  Cloud c;
  for (int i = 0; i < n; ++i) {
    const double x = (i % 101 - 50) * 0.10;
    const int group = variant % 3 + 1;
    const double z = (variant % 14) * 0.45 + 0.01 + (i % group) * 0.2;
    c.emplace_back(x, (i % group) * 0.35 + (variant % 5 - 2) * x / 10, z);
  }
  return c;
}

#ifdef LINE_COMPARE_BASELINE
template<class A, class B>
void measure(const char* name, int repeats, A old_fn, B new_fn) {
  std::array<double, 7> a{}, b{};
  volatile double sink = 0;
  const auto run = [&](auto fn) {
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < repeats; ++i) sink += fn();
    return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count() / repeats;
  };
  for (int i = 0; i < 7; ++i) {
    if (i % 2) b[i] = run(new_fn);
    a[i] = run(old_fn);
    if (!(i % 2)) b[i] = run(new_fn);
  }
  std::sort(a.begin(), a.end());
  std::sort(b.begin(), b.end());
  std::cout << name << " median us old " << a[3] << " new " << b[3] << " ratio " << a[3]/b[3] << '\n';
}

void compare() {
  Config cfg;
  int matched = 0;
  for (int i = 0; i < 84; ++i) {
    const auto data = array_data(101 + (i % 4) * 117, i);
    const auto old = baseline_extract(data, Vec::Zero(), cfg, nullptr);
    const auto current = extract_wires(data, Vec::Zero(), cfg);
    check(old.size() == current.size(), "candidate count");
    for (size_t j = 0; j < old.size(); ++j) {
      const auto& a = old[j];
      const auto& b = current[j];
      check(a.foot_world == b.foot_world && a.yaw == b.yaw && a.sag == b.sag &&
            a.slope == b.slope && a.span == b.span && a.inliers == b.inliers && a.rms == b.rms,
            "changed fitted values");
      ++matched;
    }
  }
  check(matched > 0, "empty comparison");
  std::cout << "84 fixed arrays, " << matched << " candidates identical\n";
  auto points = buffer(500, 40);
  Frame fresh, reused;
  baseline_unpack(points, fresh, false);
  unpack_cloud(points, reused, false);
  check(fresh.points_world == reused.points_world, "point decoding differs");
  measure("20000 points", 100,
          [&] { Frame f; baseline_unpack(points, f, false); return f.points_world.size(); },
          [&] { unpack_cloud(points, reused, false); return reused.points_world.size(); });
  Image img;
  img.width = 640; img.height = 480; img.step = 1920; img.encoding = "bgr8";
  img.data.resize(img.step * img.height, 123);
  measure("BGR access", 500,
          [&] { return baseline_image(img, cfg.camera).ptr(1)[0]; },
          [&] { return read_bgr_view(img, cfg.camera).ptr(1)[0]; });
  // Combined hot path over fixed byte buffers. No callbacks or mission timing.
  const auto data = array_data(101, 4);
  for (std::size_t i = 0; i < data.size(); ++i) {
    const auto xyz = data[i].cast<float>().eval();
    std::memcpy(points.data.data() + i * points.point_step + 4, xyz.data(), 12);
  }
  const auto combined = [&](bool old) {
    Frame temp;
    auto& f = old ? temp : reused;
    if (old) baseline_unpack(points, f, false);
    else unpack_cloud(points, f, false);
    f.bgr = old ? baseline_image(img, cfg.camera) : read_bgr_view(img, cfg.camera);
    const auto wires = old ? baseline_extract(f.points_world, Vec::Zero(), cfg, nullptr)
                           : extract_wires(f.points_world, Vec::Zero(), cfg);
    check(!wires.empty(), "combined fit");
    const auto vision = old ? baseline_detect(f, wires.front(), cfg) : detect_image(f, wires.front(), cfg);
    return wires.front().inliers + vision.support;
  };
  check(combined(true) == combined(false), "combined output differs");
  measure("decode + BGR + fit + scan", 10,
          [&] { return combined(true); }, [&] { return combined(false); });
  // Dense repeated abscissas exercise the excluded neighbour interval.
  Cloud dense;
  for (int i = 0; i < 2000; ++i) dense.emplace_back((i % 4 - 1.5) * 0.1, 0, 0.8);
  check(baseline_extract(dense, Vec::Zero(), cfg, nullptr).empty() &&
        extract_wires(dense, Vec::Zero(), cfg).empty(), "dense cross section");
  measure("dense rejection", 3,
          [&] { return baseline_extract(dense, Vec::Zero(), cfg, nullptr).size(); },
          [&] { return extract_wires(dense, Vec::Zero(), cfg).size(); });
  for (int n : {101, 500}) {
    const auto data = array_data(n, 4);
    measure(n == 101 ? "fit 101" : "fit 500", 10,
            [&] { return baseline_extract(data, Vec::Zero(), cfg, nullptr).size(); },
            [&] { return extract_wires(data, Vec::Zero(), cfg).size(); });
  }
}
#endif
}  // namespace

int main() {
  conversion();
  Config cfg;
  cfg.enable_vision = false;
  cfg.window_s = 5;
  Perception window(cfg);
  Frame f;
  for (int i = 0; i < 512; ++i) {
    f.stamp = 1.0 + i * 0.001;
    check(window.update(f).status == Status::no_target, "empty scan");
  }
  f.stamp = 1.512;
  check(window.update(f).status == Status::invalid, "scan history must be bounded");
  f.stamp += 0.001;
  check(window.update(f).status == Status::no_target, "recover after history overflow");
  f.points_world.assign(1000001, Vec(0, 0, 1));
  f.stamp += 0.001;
  check(window.update(f).status == Status::invalid, "point history must be bounded");
  f.points_world.clear();
  f.stamp += 0.001;
  check(window.update(f).status == Status::no_target, "recover after point overflow");
  check(extract_wires(array_data(101, 3), Vec::Zero(), Config{}).size() == 1, "flat input");
#ifdef LINE_COMPARE_BASELINE
  compare();
#endif
  std::cout << "processing checks passed\n";
}
