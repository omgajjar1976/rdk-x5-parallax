#include "parallax_car/safety_gate.hpp"

#include <algorithm>
#include <cmath>

#include "parallax_car/car.hpp"

namespace parallax {
namespace {
constexpr double kStaleS = 0.3;
constexpr double kMaxSpeed = 30 / 3.6;
}  // namespace

void SafetyGate::command(double speed, double steer, double now) {
  speed = std::isfinite(speed) ? std::min(std::max(speed, 0.0), kMaxSpeed) : 0.0;
  steer = std::isfinite(steer) ? std::min(std::max(steer, -car::kMaxSteerRad), car::kMaxSteerRad) : 0.0;
  cmd_ = {speed, steer};
  t_ = now;
}

SafetyGate::Out SafetyGate::gate(double now) const {
  Out out = cmd_;
  if (stopped_ || now - t_ > kStaleS) out.speed = 0.0;
  return out;
}

}  // namespace parallax
