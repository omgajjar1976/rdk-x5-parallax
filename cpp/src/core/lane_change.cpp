#include "parallax_car/lane_change.hpp"

#include <algorithm>
#include <cmath>

namespace parallax {

bool side_blocked(const std::vector<Point>& points, int side, double lane_width) {
  const double centre = side * lane_width;
  int hits = 0;
  for (const Point& p : points) {
    if (p.z < 0.25f || p.z > 2.2f) continue;  // the road, and what hangs above a car
    if (p.x < -kSideBackM || p.x > kSideFrontM) continue;
    if (std::abs(p.y - centre) > kSideHalfM) continue;
    if (++hits >= kSideMinPoints) return true;
  }
  return false;
}

Path change_path(const LaneFit& fit, int side, double lane_width) {
  Path path;
  for (double x = -2.0; x <= kChangeLenM + kChangeSettleM + 30.0; x += 1.0) {
    const double near = std::clamp(x, 0.0, 25.0);  // the lane is fitted this far; straight on beyond
    const double centre = centre_y(fit, near) + (x - near) * (fit[1] + 50.0 * fit[2]);
    const double u = std::clamp(x / kChangeLenM, 0.0, 1.0);
    const double shift = u * u * (3.0 - 2.0 * u);  // smoothstep: no sideways speed at either end
    path.push_back({x, centre + side * lane_width * shift});
  }
  return path;
}

}  // namespace parallax
