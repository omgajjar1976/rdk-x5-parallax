// Odometer positions of stop-line sightings on stdin, 0.1 s apart -> where the line is held, for
// tests/test_line_correction.py.
#include <cstdio>
#include <iostream>

#include "parallax_car/junction.hpp"

int main() {
  parallax::Approach a;
  double at = 0;
  for (int i = 0; std::cin >> at; ++i) a.see(15.0, at - 15.0, i * 0.1, true);
  std::printf("%.4f\n", a.line().value_or(-1.0));
  return 0;
}
