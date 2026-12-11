// Where the car has gone: distance from the rear wheels, heading from the gyro. No ROS.
// The gyro's constant offset is learnt whenever the wheels stand still.
#pragma once

#include <optional>
#include <utility>

namespace parallax {

class Odometry {
 public:
  // rate: yaw rate (rad/s, left positive) over the last dt seconds.
  void gyro(double rate, double dt);
  // Rear wheel angles (rad, cumulative) -> metres moved since the last reading.
  double wheel(double left, double right);

  bool still() const;
  double x() const { return x_; }
  double y() const { return y_; }
  double heading() const { return th_; }
  double bias() const { return bias_; }

 private:
  double x_ = 0, y_ = 0, th_ = 0, bias_ = 0;
  int bias_n_ = 0, quiet_ = 25;  // the car starts standing
  std::optional<std::pair<double, double>> wheels_;
};

}  // namespace parallax
