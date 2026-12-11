// A path and a cloud on stdin -> "gap y" of the nearest object along the path, or "none", for tests/test_lidar.py.
#include <cstdio>
#include <iostream>

#include "parallax_car/lidar_geom.hpp"

int main() {
  using namespace parallax;
  size_t n = 0;
  std::cin >> n;
  Path path(n);
  for (auto& p : path) std::cin >> p[0] >> p[1];
  std::vector<Point> cloud;
  for (Point p; std::cin >> p.x >> p.y >> p.z;) cloud.push_back(p);
  if (const auto found = nearest(cloud, std::nullopt, path)) std::printf("%.4f %.4f\n", found->gap, found->y);
  else std::printf("none\n");
  return 0;
}
