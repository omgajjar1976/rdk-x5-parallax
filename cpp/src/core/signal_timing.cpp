#include "parallax_car/signal_timing.hpp"

#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>

namespace parallax {
namespace {
double wrapped(double v, double cycle) {  // as Python's %
  const double m = std::fmod(v, cycle);
  return m < 0 ? m + cycle : m;
}
}  // namespace

SignalTiming SignalTiming::from_json_text(const std::string& text) {
  const auto j = nlohmann::json::parse(text);
  SignalTiming out;
  out.cycle_ = j.at("cycle").get<double>();
  out.amber_ = j.at("amber").get<double>();
  for (const auto& [key, list] : j.at("green").items()) {
    Windows w;
    for (const auto& pair : list) w.emplace_back(pair.at(0).get<double>(), pair.at(1).get<double>());
    std::sort(w.begin(), w.end());
    out.green_[key] = std::move(w);
  }
  return out;
}

const SignalTiming::Windows* SignalTiming::windows(const std::string& junction, const std::string& road,
                                                   const std::string& dir) const {
  const bool left = dir == "l" || dir == "L" || dir == "t";
  const auto it = green_.find(junction + "|" + road + "|" + (left ? "l" : "s"));
  return it == green_.end() || it->second.empty() ? nullptr : &it->second;
}

std::optional<SignalTiming::State> SignalTiming::state(const std::string& junction, const std::string& road,
                                                       const std::string& dir, double t) const {
  const Windows* w = windows(junction, road, dir);
  if (!w) return std::nullopt;
  const double u = wrapped(t, cycle_);
  for (const auto& [a, b] : *w) {
    if (a <= u && u < b) return State{"green", b - u};
    if (b <= u && u < b + amber_) return State{"amber", b + amber_ - u};
  }
  double left = cycle_;
  for (const auto& [a, b] : *w) left = std::min(left, wrapped(a - u, cycle_));
  return State{"red", left};
}

std::optional<double> SignalTiming::wait(const std::string& junction, const std::string& road, const std::string& dir,
                                         double t) const {
  const Windows* w = windows(junction, road, dir);
  if (!w) return std::nullopt;
  const double u = wrapped(t, cycle_);
  for (const auto& [a, b] : *w)
    if (a <= u && u <= b - kMinCrossS) return 0.0;
  double next = cycle_;
  for (const auto& [a, b] : *w) next = std::min(next, wrapped(a - u, cycle_));
  return next;
}

std::optional<double> SignalTiming::expected_wait(const std::string& junction, const std::string& road,
                                                  const std::string& dir) const {
  const Windows* w = windows(junction, road, dir);
  if (!w) return std::nullopt;
  double red = cycle_;
  for (const auto& [a, b] : *w) red -= b - a;
  return red * red / (2 * cycle_);
}

}  // namespace parallax
