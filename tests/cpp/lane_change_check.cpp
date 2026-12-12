// Lane change: the blind-spot check, the S-path, following it to the camera's hand-over, and the route that asks for it.
// Run by tests/test_lane_change.py with the town map as the argument.
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "parallax_car/car.hpp"
#include "parallax_car/guidance.hpp"
#include "parallax_car/junction.hpp"
#include "parallax_car/lane_change.hpp"
#include "parallax_car/route_map.hpp"

using namespace parallax;

#define CHECK(x)                                                  \
  do {                                                            \
    if (!(x)) {                                                   \
      std::printf("failed at line %d: %s\n", __LINE__, #x);       \
      std::exit(1);                                               \
    }                                                             \
  } while (0)

static std::vector<Point> cluster(float x, float y, float z, int n = 5) {
  std::vector<Point> points;
  for (int i = 0; i < n; ++i) points.push_back({x + 0.1f * i, y, z});
  return points;
}

int main(int argc, char** argv) {
  CHECK(argc == 2);
  const double w = 5.375;

  // ---- the blind spot
  CHECK(!side_blocked({}, 1, w));
  CHECK(side_blocked(cluster(0, 5.4f, 0.8f), 1, w));    // beside, on the left
  CHECK(!side_blocked(cluster(0, 5.4f, 0.8f), -1, w));  // ... does not block the right
  CHECK(side_blocked(cluster(0, -5.4f, 0.8f), -1, w));
  CHECK(side_blocked(cluster(-25, 5.4f, 0.8f), 1, w));  // coming up from behind
  CHECK(side_blocked(cluster(18, 5.4f, 0.8f), 1, w));   // where the S ends
  CHECK(!side_blocked(cluster(-35, 5.4f, 0.8f), 1, w));
  CHECK(!side_blocked(cluster(30, 5.4f, 0.8f), 1, w));
  CHECK(!side_blocked(cluster(0, 0.5f, 0.8f), 1, w));    // our own lane
  CHECK(!side_blocked(cluster(0, 10.8f, 0.8f), 1, w));   // two lanes over
  CHECK(!side_blocked(cluster(0, 5.4f, 0.1f), 1, w));    // the road
  CHECK(!side_blocked(cluster(0, 5.4f, 3.0f), 1, w));    // overhead
  CHECK(!side_blocked(cluster(0, 5.4f, 0.8f, 2), 1, w));  // too few returns

  // ---- the S-path, to both sides, from a car a little off its lane
  for (const int side : {1, -1}) {
    const LaneFit fit{0.2, 0.0, 0.0, w / 2};
    const Path path = change_path(fit, side, w);
    double before = -1e9, worst_bend = 0;
    for (size_t i = 0; i < path.size(); ++i) {
      const double x = path[i][0], y = path[i][1];
      if (x <= 0) CHECK(std::abs(y - 0.2) < 1e-6);
      if (x >= kChangeLenM) CHECK(std::abs(y - (0.2 + side * w)) < 1e-6);
      CHECK(side * y >= side * before - 1e-9 || before < -1e8);  // never back
      before = y;
      if (i > 0 && i + 1 < path.size())
        worst_bend = std::max(worst_bend, std::abs(path[i + 1][1] - 2 * y + path[i - 1][1]));  // 1 m apart
    }
    CHECK(worst_bend * kChangeSpeedMps * kChangeSpeedMps < 1.3);  // sideways acceleration, m/s^2

    // ---- following it: the car ends one lane over, and the camera's lane takes over only after the S
    Crossing car_;
    CHECK(car_.start_change(path, w / 2));
    CHECK(car_.changing());
    CHECK(!car_.start_change(path, w / 2));  // one at a time
    double x = 0, y = 0, th = 0;
    int steps = 0;
    while (car_.changing() && steps < 1000) {
      const double ds = kChangeSpeedMps / 15.0;
      const double steer = car_.path_steering(kChangeSpeedMps).value_or(0.0);
      const double dth = ds * std::tan(steer) / car::kWheelbaseM;
      x += ds * std::cos(th + dth / 2);
      y += ds * std::sin(th + dth / 2);
      th += dth;
      car_.move_by(ds, dth, kChangeSpeedMps);
      car_.see_lane(car_.virtual_lane());  // a camera that agrees
      ++steps;
    }
    CHECK(!car_.changing());
    CHECK(car_.take_change_done());
    CHECK(!car_.take_change_done());
    CHECK(car_.odometer() >= kChangeLenM + kChangeSettleM);
    CHECK(std::abs(y - (0.2 + side * w)) < 0.6);
    CHECK(std::abs(th) < 0.1);
  }

  // ---- a late change: the car stops at the line before the camera has agreed (no paint there). The change is done all the same, and the
  // path through the junction placed while still in the old lane is dropped, to be placed again from the new one
  {
    Crossing car_;
    const Path path = change_path({0.0, 0.0, 0.0, w / 2}, 1, w);
    CHECK(car_.start_change(path, w / 2));
    car_.see_map_path({{30.0, 0.0}, {40.0, 8.0}}, w / 2);
    CHECK(car_.has_map_path());
    for (double driven = 0; driven < kChangeLenM - 2.0; driven += 0.2) car_.move_by(0.2, 0.0, 2.0);
    car_.move_by(0.0, 0.0, 0.0);
    CHECK(car_.changing());  // standing half way across: not done
    for (double driven = 0; driven < 3.0; driven += 0.2) car_.move_by(0.2, 0.0, 2.0);
    CHECK(car_.changing());  // across, still rolling, no line near: the camera's word is waited for
    car_.move_by(0.0, 0.0, 0.0);
    CHECK(!car_.changing());
    CHECK(car_.take_change_done());
    CHECK(!car_.has_map_path());
  }

  // (stop line, used by every approach) paint far from the map's line is not the line; a sighting near it still places it
  {
    Approach a;
    a.expect(15.0);
    for (int k = 0; k < 6; ++k) a.see(19.0, 0.0, k * 0.1, true);
    CHECK(!a.line());
    for (int k = 0; k < 6; ++k) a.see(16.2, 0.0, 1.0 + k * 0.1, true);
    CHECK(a.line() && std::abs(*a.line() - 16.2) < 0.01);
  }

  // ---- the route: a change on the road the car is on only with room, and the guide says so
  const RouteMap map = RouteMap::load(argv[1]);
  const std::string start = "END_J01_W_J01_0", other = "END_J01_W_J01_1";
  RouteConditions drives;
  drives.no_uturn = true;
  const auto near = map.route(start, 4.0, "J01_J02", 20.0, drives);
  CHECK(near && near->lanes.size() > 1 && near->lanes[1]->id == other && near->links[0] == nullptr);
  const auto late = map.route(start, 12.0, "J01_J02", 20.0, drives);  // 28 m before the stop line: keeps its lane
  CHECK(late && late->lanes[1]->id != other);
  RouteConditions keeps;
  keeps.keep_lane = true;
  const auto kept = map.route(start, 4.0, "J01_J02", 20.0, keeps);
  CHECK(kept && kept->lanes[1]->id != other);
  CHECK(near->cost_s < kept->cost_s);  // the one left turn is quicker than the way round

  const Guide guide(*near, 4.0, 20.0);
  const MapLane* target = guide.change_needed(*near->lanes[0]);
  CHECK(target && target->id == other);
  const Guide after = guide.after_change(*target, 30.0, 26.0);
  CHECK(after.route().lanes.front() == target);
  CHECK(after.change_needed(*target) == nullptr);
  CHECK(after.goal() == guide.goal());

  std::puts("lane change checks passed");
}
