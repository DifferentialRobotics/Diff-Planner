#include "line_approach/timing.hpp"
#include <iostream>
#include <map>
#include <random>

using namespace line_approach::timing;
int main() {
  int failures = 0;
  const auto check = [&](bool ok, const char* msg) {
    if (!ok) { std::cerr << "FAIL " << msg << '\n'; ++failures; }
  };
  Epoch epoch;
  check(!epoch.changed({100, 3}) && !epoch.changed({100, 4}) &&
        epoch.changed({99, 5}) && epoch.changed({101, 4}), "distinguish pause from rollback");
  Stream s;
  constexpr Ns limit = 100 * ms;
  Now t{1000 * ms, 5000 * ms};
  check(!s.accept(0, t, limit) && !s.accept(t.ros + Stream::lead + 1, t, limit) &&
        !s.accept(t.ros - limit, t, limit), "zero, future, stale");
  check(s.accept(t.ros - 90 * ms, t, limit) && s.sample() == t.control - 90 * ms, "queue age");
  check(!s.accept(s.stamp(), t, limit) && !s.accept(s.stamp() - 1, t, limit), "reorder");
  check(s.fresh({t.ros, t.control + 10 * ms - 1}, limit) &&
        !s.fresh({t.ros, t.control + 10 * ms}, limit), "paused ROS clock cannot extend lifetime");
  check(!s.fresh({t.ros, t.control - 1}, limit) && !s.fresh({t.ros + limit, t.control}, limit),
        "clock changes");
  check(s.accept(t.ros + Stream::lead, t, limit) && s.sample() == t.control &&
        !s.fresh({t.ros, t.control + limit}, limit), "future skew cannot buy time");

  Pending<int> q;
  q.push(10, 1, 1); q.push(11, 2, 2); q.push(11, 3, 3); q.push(9, 4, 4);
  check(q.front()->arrival == 1 && q.front()->value == 1, "independent deadlines");
  q.push(12, 5, 5); q.push(13, 6, 6);
  check(q.front()->value == 2, "bounded FIFO");
  q.pop(); q.pop(); q.pop(); q.push(13, 8, 7);
  check(!q.front(), "late duplicate after drain");

  History<int> history(100, 10);
  history.add(100, 1); history.add(120, 2); history.add(90, 3); history.add(100, 4);
  check(history.nearest(110, 10) == 1 && !history.nearest(110, 9) &&
        history.nearest(100, 0) == 1, "ties, boundary and duplicate");
  const auto bytes = [](int n) { return std::size_t(n); };
  history.limit_bytes(3, bytes);
  check(history.nearest(90, 0) == 0 && history.nearest(100, 0) == 1 &&
        history.nearest(120, 0) == 2, "discard oldest images on byte limit");
  history.limit_bytes(1, bytes);
  check(!history.reached(0), "oversize newest cannot expose stale images");
  history.clear();
  std::map<Ns, int> reference;
  std::mt19937 rng(42);
  for (int i = 1; i <= 100000; ++i) {
    const Ns stamp = 200 + i * 4 - int(rng() % 150);
    history.add(stamp, i);
    reference.emplace(stamp, i);
    while (reference.size() > 10 || reference.begin()->first < reference.rbegin()->first - 100)
      reference.erase(reference.begin());
    const Ns query = 200 + i * 4 - int(rng() % 180);
    Ns best = 20;
    int value = 0;
    for (auto [at, id] : reference) {
      const Ns distance = std::abs(at - query);
      if (distance < best || (!value && distance == best)) { best = distance; value = id; }
    }
    if (history.nearest(query, 20) != value) { check(false, "reference equivalence"); break; }
  }
  if (!failures) std::cout << "timing checks passed, 100000 reference queries\n";
  return failures != 0;
}
