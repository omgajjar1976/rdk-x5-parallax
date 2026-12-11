// The rides a passenger has asked for, in order. A click while the car is on a ride adds a stop; the next one is sent a
// few seconds after the car has arrived at the last (the passenger gets out). A click when the car is idle, or a right
// click, sends the destination at once and drops the queue. Pure: no Qt, no ROS, so the rules can be checked on their
// own (tests/cpp/ride_queue_check.cpp).
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

class RideQueue {
 public:
  using Stop = std::pair<std::string, double>;  // road, metres along it
  static constexpr double kDwellS = 8.0;        // how long the car stands at a stop before the next ride is sent

  // -> the stop to send now, or nothing when it was queued behind the ride in progress.
  std::optional<Stop> request(const Stop& stop, bool on_ride, bool go_now) {
    if (go_now || !on_ride) {
      queue_.clear();
      arrived_since_.reset();
      return stop;
    }
    queue_.push_back(stop);
    return std::nullopt;
  }
  // Called every frame with the clock and whether the car reports that it has arrived. -> the next stop to send, if it
  // is time.
  std::optional<Stop> next(bool arrived, double now) {
    if (!arrived) {
      arrived_since_.reset();
      return std::nullopt;
    }
    if (!arrived_since_) arrived_since_ = now;
    if (queue_.empty() || now - *arrived_since_ < kDwellS) return std::nullopt;
    const Stop out = queue_.front();
    queue_.erase(queue_.begin());
    arrived_since_.reset();
    return out;
  }
  void clear() { queue_.clear(); }
  const std::vector<Stop>& waiting() const { return queue_; }

 private:
  std::vector<Stop> queue_;
  std::optional<double> arrived_since_;
};
