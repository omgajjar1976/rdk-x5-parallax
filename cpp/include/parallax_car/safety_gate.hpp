// Last stop before the car: latched e-stop, silent-planner brake, command limits. No ROS.
#pragma once

#include <limits>

namespace parallax {

class SafetyGate {
 public:
  struct Out {
    double speed, steer;
  };
  void command(double speed, double steer, double now);
  void estop() { stopped_ = true; }
  void reset() { stopped_ = false; }
  Out gate(double now) const;

 private:
  Out cmd_{0.0, 0.0};
  double t_ = -std::numeric_limits<double>::infinity();
  bool stopped_ = false;
};

}  // namespace parallax
