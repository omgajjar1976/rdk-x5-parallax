// Prints the junction path from the map and the lane fit the crossing steers by, for fixed cases, for
// tests/test_guidance_cpp.py.
#include <cstdio>

#include "parallax_car/guidance.hpp"
#include "parallax_car/junction.hpp"

int main(int, char** argv) {
  using namespace parallax;
  const RouteMap map = RouteMap::load(argv[1]);
  const auto route = map.route("419633751_1", 5.0, "255168047_1", 40.0);
  const Guide guide(*route);
  const LaneFit fits[] = {{0.0, 0.0, 0.0, 1.75}, {0.5, 0.0875, 0.0, 1.75}, {-0.3, -0.05, 0.004, 1.5}};
  for (const LaneFit& fit : fits) {
    const auto [points, half] = Guide::path(*guide.current(), 4.4, fit);
    std::printf("path %zu %.4f", points.size(), half);
    for (const size_t i : {size_t{0}, points.size() / 4, points.size() / 2, points.size() - 1})
      std::printf(" %.4f %.4f", points[i][0], points[i][1]);
    std::printf("\n");
  }
  // a crossing that waited at a line 10 m ahead, saw red and then green, with the map's path: the fit it steers by, at
  // the start and 12 m on
  const auto [points, half] = Guide::path(*guide.current(), 4.4, fits[1]);
  Crossing c;
  c.approach().see(10.0, 0.0, 0.0, true);
  c.approach().see(10.0, 0.0, 0.2, true);
  c.move_by(5.6, 0.0, 0.0);
  for (int i = 0; i < 6; ++i) c.see_signal(1, 0, 0.1 * i);
  c.see_map_path(points, half);
  c.see_signal(3, 0, 2.0);
  auto print_fit = [&c] {
    const LaneFit f = c.virtual_lane();
    std::printf("fit %d %.5f %.5f %.5f %.4f steer %.6f\n", static_cast<int>(c.stage()), f[0], f[1], f[2], f[3],
                c.path_steering(5.5).value_or(99.0));
  };
  print_fit();
  c.move_by(12.0, 0.0, 3.0);
  print_fit();
}
