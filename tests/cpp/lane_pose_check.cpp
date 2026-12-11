// Samples "to_line c0 c1 x y heading" on stdin, then the fit to place with, for tests/test_lane_pose.py. argv: use_pose
// c0 c1 x y heading.
#include <cstdio>
#include <iostream>
#include <string>

#include "parallax_car/guidance.hpp"

int main(int, char** argv) {
  using namespace parallax;
  const bool use = std::stoi(argv[1]) != 0;
  LanePose lane;
  double to_line, c0, c1, x, y, h;
  while (std::cin >> to_line >> c0 >> c1 >> x >> y >> h)
    lane.see(to_line, {c0, c1, 0.0, 2.69}, use ? std::optional<LaneMemory::Pose>({x, y, h}) : std::nullopt);
  const LaneMemory::Pose now{std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6])};
  const LaneFit f = lane.fit({std::stod(argv[2]), std::stod(argv[3]), 0.0, 2.69},
                             use ? std::optional<LaneMemory::Pose>(now) : std::nullopt);
  std::printf("%.6f %.6f %.6f %.6f\n", f[0], f[1], f[2], f[3]);
  return 0;
}
