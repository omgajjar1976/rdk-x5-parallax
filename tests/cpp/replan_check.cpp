// argv: map odometer last_line goal_road goal_offset road=speed,...|-  from the route of tests/test_replan.py after its
// first junction. Prints "new lane,lane,... expected_line" | "keep" | "later" | "no route"... for tests/test_replan.py.
#include <cstdio>
#include <sstream>
#include <string>

#include "parallax_car/replan.hpp"

int main(int, char** argv) {
  using namespace parallax;
  const RouteMap map = RouteMap::load(argv[1]);
  const double odometer = std::stod(argv[2]), line = std::stod(argv[3]);
  const std::pair<std::string, double> goal{argv[4], std::stod(argv[5])};
  std::map<std::string, double> speeds;
  std::stringstream list(argv[6]);
  for (std::string item; std::getline(list, item, ',');)
    if (item != "-") speeds[item.substr(0, item.find('='))] = std::stod(item.substr(item.find('=') + 1));
  const auto route = map.route("END_J01_W_J01_0", 12.0, "J21_END_J21_E", 20.0);
  Guide guide(*route, 12.0, 20.0);
  guide.advance();
  std::optional<Guide> fresh;
  switch (replan(map, guide, odometer, line, goal, {nullptr, std::nullopt, &speeds}, fresh)) {
    case Replanned::kKeep:
      std::puts("keep");
      break;
    case Replanned::kLater:
      std::puts("later");
      break;
    case Replanned::kNoRoute:
      std::puts("no route");
      break;
    case Replanned::kNew: {
      std::string lanes;
      for (const MapLane* lane : fresh->route().lanes) lanes += (lanes.empty() ? "" : ",") + lane->id;
      std::printf("new %s %.8f\n", lanes.c_str(), fresh->expected_line(odometer, line).value_or(-1.0));
    }
  }
}
