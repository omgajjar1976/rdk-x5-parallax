// Reads queries "map.json start_lane start_offset goal_road goal_offset" on stdin and prints the route for each, for
// tests/test_route_map_cpp.py to compare with the Python search: "cost length lane,lane,... dir,dir,..." or "none".
#include <cstdio>
#include <iostream>
#include <map>
#include <sstream>

#include "parallax_car/route_map.hpp"

int main() {
  using namespace parallax;
  std::map<std::string, RouteMap> maps;
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream q(line);
    std::string path, start, goal;
    double start_off, goal_off;
    q >> path >> start >> start_off >> goal >> goal_off;
    if (!maps.count(path)) maps.emplace(path, RouteMap::load(path));
    const auto route = maps.at(path).route(start, start_off, goal, goal_off);
    if (!route) {
      std::puts("none");
      continue;
    }
    std::string lanes, dirs;
    for (const MapLane* lane : route->lanes) lanes += (lanes.empty() ? "" : ",") + lane->id;
    for (const Manoeuvre& m : route->manoeuvres(start_off)) dirs += (dirs.empty() ? "" : ",") + m.dir;
    std::printf("%.6f %.6f %s %s\n", route->cost_s, route->length_m, lanes.c_str(), dirs.c_str());
  }
}
