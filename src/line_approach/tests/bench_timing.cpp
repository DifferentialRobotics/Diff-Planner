// Standalone in-memory lookup benchmark. No ROS master, transport or sensor processing.
#include "line_approach/timing.hpp"
#include <nav_msgs/Odometry.h>
#include <boost/make_shared.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace line_approach::timing;
using Ptr = nav_msgs::OdometryConstPtr;

int main() {
  constexpr Ns base = 1700000000000000000LL, step = 5 * ms;
  std::deque<Ptr> old;
  History<Ptr> history(1000 * ms, 400);
  for (int i = 0; i < 200; ++i) {
    auto m = boost::make_shared<nav_msgs::Odometry>();
    m->header.stamp.fromNSec(base + i * step);
    old.push_back(m);
    history.add(m->header.stamp.toNSec(), m);
  }
  const auto scan = [&](ros::Time t) {
    Ptr best;
    double distance = 0.05;
    for (const auto& s : old) {
      const double d = std::abs((s->header.stamp - t).toSec());
      if (d <= distance) { distance = d; best = s; }
    }
    return best;
  };
  const auto indexed = [&](ros::Time t) { return history.nearest(t.toNSec(), 50 * ms); };
  for (int mode = 0; mode < 3; ++mode) {
    std::vector<ros::Time> queries(20000);
    for (std::size_t i = 0; i < queries.size(); ++i) {
      const Ns age = mode == 0 ? -Ns(i % 5000) * 1000 :
                     mode == 1 ? (40 + i % 41) * ms : (i * 7919 % 995000) * 1000;
      queries[i].fromNSec(base + 199 * step - age);
      if (scan(queries[i]) != indexed(queries[i])) {
        std::cerr << "stamp " << queries[i].nsec << " old " << scan(queries[i])->header.stamp.nsec
                  << " new " << indexed(queries[i])->header.stamp.nsec << '\n';
        return 1;
      }
    }
    const auto measure = [&](auto lookup) {
      const auto start = std::chrono::steady_clock::now();
      std::uint64_t sum = 0;
      for (auto t : queries) sum += lookup(t)->header.stamp.nsec;
      const auto stop = std::chrono::steady_clock::now();
      if (!sum) throw std::logic_error("zero checksum");
      return std::chrono::duration<double, std::nano>(stop - start).count() / queries.size();
    };
    std::vector<double> a, b;
    for (int i = 0; i < 7; ++i) {
      if (i % 2) b.push_back(measure(indexed));
      a.push_back(measure(scan));
      if (!(i % 2)) b.push_back(measure(indexed));
    }
    std::sort(a.begin(), a.end());
    std::sort(b.begin(), b.end());
    std::cout << (mode == 0 ? "latest" : mode == 1 ? "40-80ms" : "full window")
              << " old " << a[3] << " ns new " << b[3] << " ns ratio " << a[3]/b[3] << '\n';
  }
}
