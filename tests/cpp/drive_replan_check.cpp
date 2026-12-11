// The steps of tests/test_drive_replan.py through the C++ driver: prints one line of the map status per step, for that
// test to compare.
#include <cstdio>
#include <string>

#include "parallax_car/driver.hpp"

using namespace parallax;

static Driver car(const std::string& map, bool use_odom) {
  Settings set;
  set.stop_line = true;
  set.use_lidar = false;
  set.use_odom = use_odom;
  set.map_file = map;
  set.route_from = "END_J01_W_J01_0,12.0";
  set.route_to = "J21_END_J21_E,20.0";
  return Driver(set);
}

static nlohmann::json drive(Driver& d, double seconds, double& t) {
  std::pair<Command, nlohmann::json> out;
  for (int i = 0; i < static_cast<int>(seconds / 0.1 + 0.5); ++i) {
    t += 0.1;
    d.speedometer(5.0, t);
    d.detections(static_cast<int64_t>(t * 1e9), t, {}, t);
    out = d.step(t);
  }
  return out.second.at("map");
}

int main(int, char** argv) {
  for (const std::string what : {"destination", "traffic"}) {
    Driver d = car(argv[1], false);
    d.camera(284.1, 284.1, 320.0, 176.0, 352);
    double t = 0.0;
    drive(d, 0.5, t);
    if (what == "destination") d.destination("J11_J12,30.0", t);
    else d.traffic("{\"J11_J21\": 0.3}", t);
    std::printf("%s\n", drive(d, 0.2, t).dump().c_str());
  }
}
