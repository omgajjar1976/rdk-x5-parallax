// A car standing at its line is shown "camera told(-1 none, 0 not green, 1 green) seconds" per line: prints 1 if it set
// off, for tests/test_told.py.
#include <cstdio>
#include <iostream>

#include "parallax_car/junction.hpp"

int main() {
  using namespace parallax;
  Crossing c;
  c.approach().see(10.0, 0.0, 0.0, true);
  c.approach().see(10.0, 0.0, 0.2, true);
  c.move_by(5.6, 0.0, 0.0);
  c.see_map_path({{0.0, 0.0}, {10.0, 0.0}, {30.0, 0.0}}, 2.69);
  int camera, told;
  double left;
  for (int i = 0; std::cin >> camera >> told >> left; ++i)
    c.see_signal(camera, 0, 1.0 + 0.1 * i, told < 0 ? std::nullopt : std::optional<Crossing::Told>({told == 1, left}));
  std::printf("%d\n", c.stage() == Stage::kCrossing ? 1 : 0);
}
