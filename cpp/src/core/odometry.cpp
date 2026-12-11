#include "parallax_car/odometry.hpp"

#include <algorithm>
#include <cmath>

#include "parallax_car/car.hpp"

namespace parallax {
namespace {
constexpr int kStillReadings = 25;  // wheels unmoved this many readings in a row (0.5 s): standing
constexpr double kBiasGain = 0.02;
constexpr double kBiasMax = 0.05;  // a gyro's offset is smaller than this; anything faster is the car turning
}  // namespace

bool Odometry::still() const { return quiet_ >= kStillReadings; }

void Odometry::gyro(double rate, double dt) {
  if (still() && std::abs(rate - bias_) < kBiasMax) {
    ++bias_n_;
    bias_ += (rate - bias_) * std::max(kBiasGain, 1.0 / bias_n_);  // a plain mean at first
  } else if (0.0 < dt && dt < 0.5) {
    th_ += (rate - bias_) * dt;
  }
}

double Odometry::wheel(double left, double right) {
  if (!wheels_) {
    wheels_ = {left, right};
    return 0.0;
  }
  const double ds = (left - wheels_->first + right - wheels_->second) / 2.0 * car::kWheelRadiusM;
  wheels_ = {left, right};
  quiet_ = ds == 0.0 ? quiet_ + 1 : 0;
  x_ += ds * std::cos(th_);
  y_ += ds * std::sin(th_);
  return ds;
}

}  // namespace parallax
