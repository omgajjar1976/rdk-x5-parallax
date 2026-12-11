// Routes with signals and slow traffic, for tests/test_signal_timing.py. argv: map.json plan.json; stdin "start offset
// goal offset t0": prints "cost lane,lane,... colour seconds_left" (the last two: J11's north-south left arrow at t0).
#include <cstdio>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>

#include "parallax_car/route_map.hpp"

int main(int, char** argv) {
  using namespace parallax;
  const RouteMap map = RouteMap::load(argv[1]);
  std::ifstream f(argv[2]);
  const SignalTiming timing = SignalTiming::from_json_text(std::string(std::istreambuf_iterator<char>(f), {}));
  const std::map<std::string, double> speeds{{"J10_J11", 4.0}};
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream q(line);
    std::string start, goal;
    double start_off, goal_off, t0;
    q >> start >> start_off >> goal >> goal_off >> t0;
    const auto route = map.route(start, start_off, goal, goal_off, {&timing, t0, &speeds});
    std::string lanes;
    for (const MapLane* lane : route->lanes) lanes += (lanes.empty() ? "" : ",") + lane->id;
    const auto s = timing.state("J11", "J10_J11", "l", t0);
    std::printf("%.8f %s %s %.8f\n", route->cost_s, lanes.c_str(), s->colour.c_str(), s->left);
  }
}
