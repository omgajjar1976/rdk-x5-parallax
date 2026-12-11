// Prints expected_heads() and heads_of_ours() for fixed cases, for tests/test_signal_map_cpp.py to compare with the
// Python version.
#include <cstdio>

#include "parallax_car/signal_map.hpp"

int main() {
  using namespace parallax;
  const auto heads = parse_map_heads("1,-3.0,2.4/3,-3.0,2.4/1,-6.0,2.4,0");
  const LaneFit lanes[] = {{0.0, 0.0, 0.0, 1.75}, {0.5, 0.0875, 0.0, 1.75}, {-0.3, -0.05, 0.004, 1.5}};
  for (const LaneFit& fit : lanes)
    for (const ExpectedHead& e : expected_heads(heads, 4.5, fit, 284.1, 284.1, 320.0, 176.0))
      std::printf("%.4f %.4f %.4f %.4f %d\n", e.u, e.v, e.w, e.h, e.mine ? 1 : 0);
  const auto want = expected_heads(heads, 4.5, lanes[0], 284.1, 284.1, 320.0, 176.0);
  const Head a{{int(want[0].u - 4), int(want[0].v - 9), 8, 18}, 3},
      b{{int(want[1].u - 3), int(want[1].v - 8), 7, 16}, 3};
  const Head cross{{int(want[2].u - 4), int(want[2].v - 9), 8, 18}, 1};
  const auto shifted = [](Head h) {
    h.box[0] -= 50;
    return h;
  };
  std::printf("%d %d %d %d %d %d\n", heads_of_ours({a, b, cross}, want), heads_of_ours({cross}, want),
              heads_of_ours({a, Head{b.box, 1}}, want), heads_of_ours({Head{a.box, 0}, b}, want),
              heads_of_ours({shifted(a), shifted(b), shifted(Head{cross.box, 3})}, want),
              heads_of_ours({Head{{10, 10, 8, 18}, 3}}, want));
}
