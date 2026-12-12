// The car's map and route search: roads, lanes, turn connections (map.json from sim/make_map.py), and the cheapest way
// from where the car is to a place on a road, lane by lane. No ROS. The same algorithm as src/route_map.py.
//
// Cost is time: every lane portion takes length / speed; a turn adds a penalty (a left turn gives way, a u-turn is a
// last resort); a lane change adds a penalty. Lanes are numbered from the right (0).
#pragma once

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "parallax_car/signal_timing.hpp"

namespace parallax {

using Point2 = std::array<double, 2>;

struct MapLane {
  std::string id, road, from, to;  // from/to: the junctions at its ends
  int index = 0;
  double width = 0, speed = 0, length = 0;
  double stop_back_m = 0;        // the stop line is painted this far before the lane's end (0: none)
  std::string heads_s, heads_l;  // the junction's signal heads from the stop point (signal_map.hpp): mine for
                                 // straight/right, for a left turn
  std::vector<Point2> shape;
};

// The point s metres along a lane's drawn shape (its ends beyond them).
Point2 along(const std::vector<Point2>& shape, double s);

struct MapLink {
  std::string to, dir;      // dir: s straight, l left, r right, t u-turn, L partial left, R partial right
  std::vector<Point2> via;  // the turn path through the junction
  double length = 0;
  bool signalled = false;
  bool far = false;  // a turn into the farther lane of the new road: only the ends are drawn, the car makes its own arc
};

struct Manoeuvre {
  double at_m = 0;                                // distance from the start to the junction
  std::string dir, junction, from_lane, to_lane;  // dir "change" for a lane change
  bool signalled = false;
};

struct Route {
  std::vector<const MapLane*> lanes;  // in order; a lane change is two lanes of one road in a row
  std::vector<const MapLink*> links;  // between consecutive lanes; null for a lane change
  double cost_s = 0, length_m = 0;
  std::vector<std::string> roads() const;
  std::vector<Manoeuvre> manoeuvres(double start_offset = 0.0) const;
};

// What the search knows beyond the map: the junctions' timetable (with the time the car sets off, else the average wait
// is counted) and what traffic is making on roads that are slower than their limit.
// A lane change on the road the car stands on needs this much road ahead of it before the stop line (lane_change.hpp).
constexpr double kChangeRoomM = 32.0;

struct RouteConditions {
  const SignalTiming* timing = nullptr;
  std::optional<double> t0;
  const std::map<std::string, double>* speeds = nullptr;
  bool keep_lane = false;  // a route the car can drive as it is: no lane change and no u-turn
  bool no_uturn = false;   // a car that changes lanes itself but cannot turn round: no u-turn, a change on its road only with room
};

class RouteMap {
 public:
  static RouteMap load(const std::string& path);
  static RouteMap from_json_text(const std::string& text);

  const std::map<std::string, MapLane>& lanes() const { return lanes_; }
  const std::vector<MapLink>& links_from(const std::string& lane) const { return next_.at(lane); }
  // Cheapest route from start_lane at start_offset (m) to goal_offset (m) along goal_road (any lane); nothing if none.
  std::optional<Route> route(const std::string& start_lane, double start_offset, const std::string& goal_road,
                             double goal_offset, const RouteConditions& now = {}) const;
  // Seconds the search would charge for a route as it stands (to compare routes under the same signals and traffic).
  double drive_time(const Route& route, double start_offset, double goal_offset, const RouteConditions& now) const;

 private:
  struct Move {
    std::string to;
    const MapLink* link;  // null: lane change
    double cost;
  };
  // arrive: seconds after setting off at which the car is at the end of `lane`
  std::vector<Move> moves(const MapLane& lane, double arrive, const RouteConditions& now) const;

  std::map<std::string, MapLane> lanes_;
  std::map<std::string, std::vector<MapLink>> next_;
  std::map<std::string, std::vector<const MapLane*>> road_lanes_;  // by index
};

}  // namespace parallax
