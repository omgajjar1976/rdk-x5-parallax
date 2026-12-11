// What the front LiDAR says is in the way: anything solid in our lane. No ROS.
// Points are in the car frame: x forward from the rear axle, y left, z up from the road.
#pragma once

#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "parallax_car/lane_geom.hpp"

namespace parallax {

struct Point {
  float x, y, z;
};

struct Obstacle {
  double gap;  // from the front bumper, m
  double y, height;
  int points;
};

using Path = std::vector<std::array<double, 2>>;  // (x, y) in the car frame, from the car on

// The nearest object in the way, or nothing. The way is our lane (`fit`), or through a junction the path itself (when
// not empty): a parabola fitted to a turn swings metres off it, onto the posts and kerbs of the corner.
std::optional<Obstacle> nearest(const std::vector<Point>& points, const std::optional<LaneFit>& fit,
                                const Path& path = {});

// Turns successive scans into a speed limit, with the planner's own braking rules.
class Guard {
 public:
  struct Cap {
    double speed;  // infinity: no limit
    const char* why;
  };
  void see(const std::optional<Obstacle>& found, double t, double ego_speed);
  Cap speed_cap(double t, double ego_speed) const;

  bool has_scanned() const { return last_scan_.has_value(); }
  const std::optional<double>& gap() const { return gap_; }
  const std::optional<double>& y() const { return y_; }
  const std::optional<double>& object_speed() const { return object_speed_; }

 private:
  struct Scan {
    double t, gap, ego;
  };
  std::vector<Scan> seen_;
  std::optional<double> gap_, y_, last_scan_, object_speed_;
};

}  // namespace parallax
