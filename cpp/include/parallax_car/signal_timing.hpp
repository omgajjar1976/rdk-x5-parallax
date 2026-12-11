// The signal timetable the car is sent by the junctions (a simplification of SPaT for fixed-time signals); see
// src/signal_timing.py. The camera stays the authority at the line: this says what to expect, never to go. No ROS.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace parallax {

constexpr double kMinCrossS = 4.0;  // a green with less than this left is no green to plan on

class SignalTiming {
 public:
  struct State {
    std::string colour;  // green, amber, red
    double left;         // seconds until it changes
  };
  // {"cycle": s, "amber": s, "green": {"junction|road|s or l": [[from, to], ...]}}; throws on a malformed text.
  static SignalTiming from_json_text(const std::string& text);

  std::optional<State> state(const std::string& junction, const std::string& road, const std::string& dir,
                             double t) const;
  // Seconds a car arriving at t stands before it can go through; nothing for an unknown movement.
  std::optional<double> wait(const std::string& junction, const std::string& road, const std::string& dir,
                             double t) const;
  // The wait averaged over arriving at any moment: red^2 / (2 cycle).
  std::optional<double> expected_wait(const std::string& junction, const std::string& road,
                                      const std::string& dir) const;

 private:
  using Windows = std::vector<std::pair<double, double>>;
  const Windows* windows(const std::string& junction, const std::string& road, const std::string& dir) const;
  double cycle_ = 0, amber_ = 0;
  std::map<std::string, Windows> green_;
};

}  // namespace parallax
