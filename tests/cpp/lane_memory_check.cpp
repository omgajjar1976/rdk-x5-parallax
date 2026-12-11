// Prints what LaneMemory remembers, for fixed cases, for tests/test_lane_memory.py.
#include <cstdio>

#include "parallax_car/lane_geom.hpp"

int main() {
  using namespace parallax;
  LaneMemory m;
  const auto show = [](const std::optional<LaneFit>& f) {
    if (f) std::printf("%.5f %.5f %.5f %.2f\n", (*f)[0], (*f)[1], (*f)[2], (*f)[3]);
    else std::printf("none\n");
  };
  show(m.predict({0, 0, 0}, 0.0));
  m.anchor_at({0.3, 0.02, 0.0, 2.69}, {0, 0, 0}, 0.0);
  show(m.predict({10, 0, 0}, 1.0));
  show(m.predict({20, 1.0, 0.1}, 2.0));
  show(m.predict({45, 0, 0}, 1.0));
  show(m.predict({5, 0, 0}, 13.0));
  m.anchor_at({-0.2, -0.03, 0.002, 2.69}, {3, 1, 0.2}, 0.0);
  show(m.predict({18, 2.5, 0.25}, 3.0));
  return 0;
}
