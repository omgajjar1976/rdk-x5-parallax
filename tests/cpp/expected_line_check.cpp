// Prints where the map puts the next stop line, for fixed cases, for tests/test_expected_line.py.
#include <array>
#include <cstdio>
#include <memory>
#include <vector>

#include "parallax_car/guidance.hpp"
#include "parallax_car/junction.hpp"

int main(int, char** argv) {
  using namespace parallax;
  const RouteMap map = RouteMap::load(argv[1]);
  const auto route = map.route("END_J01_W_J01_0", 12.0, "J00_J01", 40.0);
  Guide guide(*route, 12.0);
  const auto show = [](const std::optional<double>& v) {
    if (v) std::printf("%.3f\n", *v);
    else std::printf("none\n");
  };
  show(guide.expected_line(0.0, std::nullopt));  // first junction: from where the route started
  show(guide.expected_line(3.0, std::nullopt));
  guide.advance();
  show(guide.expected_line(120.0, std::nullopt));  // after a junction without a line behind
  show(guide.expected_line(120.0, 28.0));          // on from the line behind
  // the junction stops at a predicted line the camera never sees: where it starts waiting
  Crossing c;
  c.approach().expect(28.0);
  for (int i = 0; i < 400 && c.stage() == Stage::kApproach; ++i) {
    const auto cap = c.approach().speed_cap(c.odometer());
    const double v = cap ? std::min(5.5, *cap) : 5.5;
    c.move_by(v * 0.05, 0.0, v);
  }
  std::printf("%s %.3f %.3f\n", to_string(c.stage()), c.odometer(), c.approach().line().value_or(-1.0));
  // the destination: after the last junction movement, measured from that junction's line; before it, nothing
  Guide trip(*route, 12.0, 40.0);
  show(trip.goal_position(28.0));
  while (trip.current()) trip.advance();
  show(trip.goal_position(std::nullopt));
  show(trip.goal_position(28.0 + 3 * 79.0));
  // a route with no junction: from where it started
  const auto short_route = map.route("END_J01_W_J01_0", 12.0, "END_J01_W_J01", 30.0);
  show(Guide(*short_route, 12.0, 30.0).goal_position(std::nullopt));
  // the car's pose in its lane: the median of the fits 5 to 30 m before the line
  LanePose pose;
  const LaneFit samples[] = {
      {9, 9, 0, 2}, {0.0, 0.01, 0, 2.7}, {0.1, -0.02, 0, 2.7}, {0.05, 0.0, 0, 2.7}, {0.41, -0.07, 0, 2.7}};
  const double to_line[] = {40, 25, 20, 12, 3};
  for (int i = 0; i < 5; ++i) pose.see(to_line[i], samples[i]);
  const LaneFit fit = pose.fit({0.41, -0.07, 0.0, 2.67});
  std::printf("%.3f %.3f %.3f %.3f\n", fit[0], fit[1], fit[2], fit[3]);
  // a right turn at J01 from the outer lane: the drawn path is a 2.7 m radius, so the guide drives an arc
  const auto turn = map.route("END_J01_W_J01_0", 12.0, "J01_J00", 20.0);
  const Guide turn_guide(*turn, 12.0);
  const auto [points, half] = Guide::path(*turn_guide.current(), 4.4, {0.0, 0.0, 0.0, 2.7});
  std::printf("%zu %.3f", points.size(), half);
  for (const size_t i : {size_t{0}, points.size() / 3, points.size() / 2, points.size() - 1})
    std::printf(" %.3f %.3f", points[i][0], points[i][1]);
  std::printf("\n");
  // the speed the bend ahead allows: a straight path none, the 7 m arc of the right turn about 3.8 m/s
  const auto cap_of = [](const std::vector<std::array<double, 2>>& path) {
    Crossing w;
    w.approach().see(10.0, 0.0, 0.0, true);  // a line 10 m ahead, driven up to and stood at
    w.approach().see(10.0, 0.0, 0.2, true);
    w.move_by(5.6, 0.0, 0.0);
    for (int i = 0; i < 6; ++i) w.see_signal(1, 0, 0.1 * i);
    w.see_map_path(path, 1.75);
    w.see_signal(3, 0, 2.0);
    return w.curve_speed_cap();
  };
  std::vector<std::array<double, 2>> straight;
  for (int x = 0; x < 70; x += 2) straight.push_back({double(x), 0.0});
  show(cap_of(straight));
  show(cap_of(points));
  // rolling through a green, the dilemma when the light changes, and clearing the junction when stopped past the line
  const auto approaching = [](double line) {
    auto c = std::make_unique<Crossing>();
    c->approach().see(line, 0.0, 0.0, true);
    c->approach().see(line, 0.0, 0.2, true);
    std::vector<std::array<double, 2>> path;
    for (int x = 0; x < 120; x += 2) path.push_back({double(x), 0.0});
    c->see_map_path(path, 1.75);
    return c;
  };
  const auto read = [](Crossing& c, int colour, double seconds, double start) {
    for (int k = 0; k < int(seconds * 10 + 0.5); ++k) c.see_signal(colour, 0, start + 0.1 * k);
  };
  {
    auto c = approaching(20.0);
    c->move_by(0.0, 0.0, 5.5);
    read(*c, 3, 2.5, 0.0);
    std::printf("%d", c->speed_cap().has_value() ? 1 : 0);
    while (c->stage() == Stage::kApproach) {
      c->move_by(0.5, 0.0, 5.5);
      read(*c, 3, 0.1, c->clock() + 0.1);
    }
    std::printf(" %s %.2f\n", to_string(c->stage()), c->odometer());
  }
  for (const double odo : {0.0, 10.0}) {
    auto c = approaching(20.0);
    c->move_by(odo, 0.0, 5.5);
    read(*c, 3, 2.0, 0.0);
    c->speed_cap();  // asked every control step: it is what latches the rolling
    c->see_signal(2, 0, 2.2);
    c->see_signal(1, 0, 2.4);
    std::printf("%d ", c->speed_cap().has_value() ? 1 : 0);
  }
  std::printf("\n");
  {
    auto c = approaching(10.0);
    c->move_by(5.6, 0.0, 0.0);
    std::printf("%s ", to_string(c->stage()));
    c->move_by(2.0, 0.0, 1.0);
    std::printf("%s ", to_string(c->stage()));
    c->move_by(0.7, 0.0, 1.0);
    std::printf("%s\n", to_string(c->stage()));
  }
  // the light watched: the ambers of the road are learned from the ones seen from start to end
  {
    LightWatch w;
    const std::pair<int, double> readings[] = {{3, 0.0}, {2, 12.0}, {1, 17.0}, {3, 30.0}, {2, 42.0}, {1, 47.0}};
    for (const auto& [colour, t] : readings) w.see(colour, 0, t);
    w.see(2, 0, 60.0);
    std::printf("%.3f %zu %.3f %d\n", w.amber_s(), w.changes().size(), w.amber_left(60.5), w.current(61.5));
  }
  return 0;
}
