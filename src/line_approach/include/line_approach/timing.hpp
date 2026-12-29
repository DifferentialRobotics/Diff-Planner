#pragma once
#include <algorithm>
#include <cstdint>
#include <deque>

namespace line_approach::timing {
using Ns = std::int64_t;
constexpr Ns ms = 1000000;
struct Now {
  Ns ros, control;
};

// Only clock observations change epochs. A late packet must never reset a stream.
class Epoch {
 public:
  bool changed(Now now) {
    const bool reset = now.ros < last_.ros || now.control < last_.control;
    last_ = now;
    return reset;
  }
 private:
  Now last_{};
};

// Account for queue time once, then age on the monotonic watchdog clock.
// /clock and sensor callbacks can be delivered in either order within a tick.
class Stream {
 public:
  static constexpr Ns lead = 15 * ms;
  bool accept(Ns stamp, Now now, Ns limit) {
    if (stamp <= stamp_ || now.ros <= 0 || stamp > now.ros + lead || now.ros - stamp >= limit)
      return false;
    stamp_ = stamp;
    arrival_ = now.control;
    sample_ = arrival_ - std::max<Ns>(0, now.ros - stamp);
    return true;
  }
  bool fresh(Now now, Ns limit) const {
    return stamp_ > 0 && now.control >= arrival_ && now.control - sample_ < limit &&
           now.ros >= stamp_ - lead && now.ros - stamp_ < limit;
  }
  Ns stamp() const { return stamp_; }
  Ns sample() const { return sample_; }
 private:
  Ns stamp_ = 0, arrival_ = 0, sample_ = 0;
};

// Sorted even with transport reordering. No ROS duration arithmetic or refcount
// operations in the search loop. Prefer the earlier sample on ties, as in bag.cpp.
template <class Ptr>
class History {
  struct Entry { Ns stamp; Ptr value; };
 public:
  History(Ns span, std::size_t capacity) : span_(std::max<Ns>(0, span)), capacity_(capacity) {}
  void clear() { data_.clear(); }
  void add(Ns stamp, const Ptr& value) {
    if (stamp <= 0 || !capacity_) return;
    if (data_.empty() || stamp > data_.back().stamp) {
      data_.push_back({stamp, value});
    } else {
      if (stamp < data_.back().stamp - span_) return;
      auto pos = lower(stamp);
      if (pos->stamp == stamp) return;
      data_.insert(pos, Entry{stamp, value});
    }
    while (data_.size() > capacity_ || data_.front().stamp < stamp - span_) data_.pop_front();
  }
  // For variable-size payloads (images), also constrain the retained bytes.
  // Called only on insertion, never on lookup. Keep a contiguous newest suffix.
  template<class Size>
  void limit_bytes(std::size_t budget, Size bytes) {
    for (std::size_t i = data_.size(); i > 0; --i) {
      const auto n = bytes(data_[i-1].value);
      if (n > budget) {
        for (std::size_t j = 0; j < i; ++j) data_.pop_front();
        return;
      }
      budget -= n;
    }
  }
  bool reached(Ns t) const { return !data_.empty() && data_.back().stamp >= t; }
  Ptr nearest(Ns t, Ns skew) const {
    if (data_.empty()) return {};
    const auto& newest = data_.back();
    if (t >= newest.stamp) return t - newest.stamp <= skew ? newest.value : Ptr{};
    const auto it = lower(t);
    if (it != data_.begin() && t - it[-1].stamp <= it->stamp - t)
      return t - it[-1].stamp <= skew ? it[-1].value : Ptr{};
    return it->stamp - t <= skew ? it->value : Ptr{};
  }
 private:
  auto lower(Ns t) const {
    return std::lower_bound(data_.begin(), data_.end(), t,
                            [](const Entry& e, Ns stamp) { return e.stamp < stamp; });
  }
  std::deque<Entry> data_;
  Ns span_;
  std::size_t capacity_;
};

template <class Ptr>
class Pending {
 public:
  static constexpr Ns wait = 60 * ms;
  struct Item { Ns stamp, arrival; Ptr value; };
  void push(Ns stamp, Ns now, const Ptr& value) {
    if (stamp <= last_) return;
    last_ = stamp;
    if (queue_.size() == 3) queue_.pop_front();
    queue_.push_back({stamp, now, value});
  }
  const Item* front() const { return queue_.empty() ? nullptr : &queue_.front(); }
  void pop() { queue_.pop_front(); }
 private:
  Ns last_ = 0;
  std::deque<Item> queue_;
};
}  // namespace line_approach::timing
