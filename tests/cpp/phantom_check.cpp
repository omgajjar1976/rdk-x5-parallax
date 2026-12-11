// The two phantom cases of 7 Dec in the C++ code: prints the decision reason for each logged box and the signal colour,
// for tests/test_tiny_box.py.
#include <cstdio>

#include "parallax_car/planner.hpp"
#include "parallax_car/signal_map.hpp"

using namespace parallax;

static void drive(const char* cls, Box box, double z) {
  Planner p(284.109, 284.109, 320.0, 352, 20 / 3.6, 0.0, 176.0);
  Decision out{};
  for (int i = 0; i < 8; ++i) {
    const double t = i * 0.1;
    p.odometry(t, 5.0);
    p.see({Obj{cls, box, z}}, t, t);
    out = p.decide(t);
  }
  std::printf("%s\n", out.reason.c_str());
}

int main() {
  drive("truck", {306, 176, 28, 9}, 0.17);
  drive("truck", {302, 176, 37, 12}, 0.42);
  drive("car", {315, 176, 10, 8}, 0.85);
  drive("car", {314, 176, 12, 7}, 1.32);
  drive("car", {270, 150, 100, 80}, 5.0);
  drive("person", {308, 150, 24, 22}, 5.0);
  drive("bus", {321, 101, 32, 15}, 9.0);
  drive("car", {290, 118, 60, 45}, 8.0);
  const std::vector<ExpectedHead> wanted = {{443, 173, 9, 23, true}, {353, 98, 9, 23, true}};
  std::printf("%d\n", heads_of_ours({{{443, 152, 10, 23}, 3}, {{348, 87, 8, 23}, 3}, {{388, 98, 2, 3}, 1}}, wanted));
  std::printf("%d\n", heads_of_ours({{{443, 152, 10, 23}, 3}, {{348, 87, 8, 23}, 3}, {{352, 100, 2, 3}, 1}}, wanted));
  return 0;
}
