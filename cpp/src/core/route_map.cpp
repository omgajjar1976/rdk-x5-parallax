#include "parallax_car/route_map.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <nlohmann/json.hpp>
#include <queue>
#include <set>
#include <sstream>
#include <tuple>

namespace parallax {

namespace {
double turn_cost(const std::string& dir) {
  if (dir == "s") return 0.0;
  if (dir == "R") return 0.5;
  if (dir == "r") return 2.0;
  if (dir == "L") return 3.0;
  if (dir == "l") return 4.0;
  if (dir == "t") return 30.0;
  return 5.0;
}
constexpr double kLaneChangeCostS = 4.0;
constexpr double kFarLaneCostS = 1.0;     // a turn into the farther lane: taken only when it leads somewhere better
constexpr double kLaneChangeMinM = 30.0;  // a road shorter than this offers no lane change

std::vector<Point2> read_shape(const nlohmann::json& j) {
  std::vector<Point2> out;
  for (const auto& p : j) out.push_back({p[0].get<double>(), p[1].get<double>()});
  return out;
}
}  // namespace

std::vector<std::string> Route::roads() const {
  std::vector<std::string> out;
  for (const MapLane* lane : lanes)
    if (out.empty() || out.back() != lane->road) out.push_back(lane->road);
  return out;
}

std::vector<Manoeuvre> Route::manoeuvres(double start_offset) const {
  std::vector<Manoeuvre> out;
  double at = -start_offset;
  for (size_t i = 0; i + 1 < lanes.size(); ++i) {
    at += lanes[i]->length;
    const MapLink* link = links[i];
    Manoeuvre m;
    m.at_m = at;
    m.junction = lanes[i]->to;
    m.from_lane = lanes[i]->id;
    m.to_lane = lanes[i + 1]->id;
    if (link == nullptr) {
      m.dir = "change";
    } else {
      m.dir = link->dir;
      m.signalled = link->signalled;
      at += link->length;
    }
    out.push_back(m);
  }
  return out;
}

Point2 along(const std::vector<Point2>& shape, double s) {
  double left = std::max(s, 0.0);
  for (size_t i = 0; i + 1 < shape.size(); ++i) {
    const double dx = shape[i + 1][0] - shape[i][0], dy = shape[i + 1][1] - shape[i][1], d = std::hypot(dx, dy);
    if (left <= d && d > 0) return {shape[i][0] + dx * left / d, shape[i][1] + dy * left / d};
    left -= d;
  }
  return shape.back();
}

RouteMap RouteMap::load(const std::string& path) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return from_json_text(text.str());
}

RouteMap RouteMap::from_json_text(const std::string& text) {
  const nlohmann::json data = nlohmann::json::parse(text);
  RouteMap map;
  for (const auto& d : data.at("lanes")) {
    MapLane lane;
    lane.id = d.at("id");
    lane.road = d.at("road");
    lane.from = d.at("from");
    lane.to = d.at("to");
    lane.index = d.at("index");
    lane.width = d.at("width");
    lane.speed = d.at("speed");
    lane.length = d.at("length");
    lane.stop_back_m = d.value("stop_back_m", 0.0);
    lane.heads_s = d.value("heads_s", "");
    lane.heads_l = d.value("heads_l", "");
    lane.shape = read_shape(d.at("shape"));
    map.next_[lane.id];
    map.lanes_[lane.id] = std::move(lane);
  }
  for (const auto& d : data.at("connections")) {
    MapLink link;
    link.to = d.at("to");
    link.dir = d.at("dir");
    link.via = read_shape(d.at("via"));
    link.length = d.at("length");
    link.signalled = d.at("signalled");
    link.far = d.value("far", false);
    map.next_[d.at("from").get<std::string>()].push_back(std::move(link));
  }
  for (const auto& [id, lane] : map.lanes_) map.road_lanes_[lane.road].push_back(&lane);
  for (auto& [road, lanes] : map.road_lanes_)
    std::sort(lanes.begin(), lanes.end(), [](const MapLane* a, const MapLane* b) { return a->index < b->index; });
  return map;
}

namespace {
// the lane's limit, or what traffic is making on its road if that is less
double speed_on(const MapLane& lane, const RouteConditions& now) {
  if (!now.speeds || now.speeds->empty()) return lane.speed;
  const auto it = now.speeds->find(lane.road);
  return std::min(lane.speed, std::max(it == now.speeds->end() ? lane.speed : it->second, 0.3));
}
}  // namespace

std::vector<RouteMap::Move> RouteMap::moves(const MapLane& lane, double arrive, const RouteConditions& now) const {
  std::vector<Move> out;
  for (const MapLink& link : next_.at(lane.id)) {
    if ((now.keep_lane || now.no_uturn) && link.dir == "t") continue;
    const MapLane& nxt = lanes_.at(link.to);
    const double speed = speed_on(nxt, now);
    double wait = 0.0;
    if (now.timing && link.signalled)
      wait = (now.t0 ? now.timing->wait(lane.to, lane.road, link.dir, *now.t0 + arrive)
                     : now.timing->expected_wait(lane.to, lane.road, link.dir))
                 .value_or(0.0);
    const double penalty = turn_cost(link.dir) + (link.far ? kFarLaneCostS : 0.0);
    out.push_back({link.to, &link, wait + link.length / speed + penalty + nxt.length / speed});
  }
  if (lane.length >= kLaneChangeMinM && !now.keep_lane) {
    const auto& siblings = road_lanes_.at(lane.road);
    for (const int other : {lane.index - 1, lane.index + 1})
      if (other >= 0 && other < static_cast<int>(siblings.size()))
        out.push_back({siblings[other]->id, nullptr, kLaneChangeCostS});
  }
  return out;
}

double RouteMap::drive_time(const Route& route, double start_offset, double goal_offset,
                            const RouteConditions& now) const {
  double total = std::max(0.0, route.lanes.front()->length - start_offset) / speed_on(*route.lanes.front(), now);
  for (size_t i = 0; i < route.links.size(); ++i) {
    if (!route.links[i]) {
      total += kLaneChangeCostS;
      continue;
    }
    for (const Move& m : moves(*route.lanes[i], total, now)) {
      if (m.link == route.links[i]) {
        total += m.cost;
        break;
      }
    }
  }
  return total - (route.lanes.back()->length - goal_offset) / speed_on(*route.lanes.back(), now);
}

std::optional<Route> RouteMap::route(const std::string& start_lane, double start_offset, const std::string& goal_road,
                                     double goal_offset, const RouteConditions& now) const {
  if (!lanes_.count(start_lane) || !road_lanes_.count(goal_road)) return std::nullopt;
  const MapLane& start = lanes_.at(start_lane);
  // A search state is (lane, passed): whether a junction has been passed since the start (see src/route_map.py).
  using State = std::pair<std::string, bool>;
  const State kStart{"#start", false};
  struct Back {
    State previous;
    const MapLink* link;
  };
  std::map<State, double> cost;
  std::map<State, Back> back;
  using Item = std::pair<double, State>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
  const auto push = [&](const State& state, double total, const State& previous, const MapLink* link) {
    const auto it = cost.find(state);
    if (total < (it == cost.end() ? 1e18 : it->second)) {
      cost[state] = total;
      back[state] = {previous, link};
      queue.push({total, state});
    }
  };
  const double remainder = std::max(0.0, start.length - start_offset) / speed_on(start, now);
  // on the road the car stands on, a lane change needs room before the stop line
  const double start_room = start.length - start.stop_back_m - start_offset;
  RouteConditions start_now = now;
  const bool too_short = now.no_uturn && start_room < kChangeRoomM;  // (the rule of a car that drives its lane changes itself)
  if (too_short) start_now.keep_lane = true;
  for (const Move& m : moves(start, remainder, start_now))
    push({m.to, m.link != nullptr}, remainder + m.cost, kStart, m.link);
  std::set<State> done;
  while (!queue.empty()) {
    const auto [c, state] = queue.top();
    queue.pop();
    if (!done.insert(state).second) continue;
    for (const Move& m : moves(lanes_.at(state.first), c, now)) {
      const State nxt{m.to, state.second || m.link != nullptr};
      if (!done.count(nxt)) push(nxt, c + m.cost, state, m.link);
    }
  }
  struct Best {
    double reach;
    State state;
    bool direct;
  };
  std::optional<Best> best;
  for (const MapLane* lane : road_lanes_.at(goal_road)) {
    for (const bool passed : {true, false}) {
      const State state{lane->id, passed};
      if (!cost.count(state) || !(passed || start.road != goal_road)) continue;
      const double reach = cost.at(state) - (lane->length - goal_offset) / speed_on(*lane, now);
      if (!best || reach < best->reach) best = Best{reach, state, false};
    }
  }
  if (start.road == goal_road && goal_offset >= start_offset) {  // ahead on the road we are on, no junction in between
    for (const MapLane* lane : road_lanes_.at(goal_road)) {
      const int changes = std::abs(lane->index - start.index);
      if (changes && (now.keep_lane || start.length < kLaneChangeMinM || too_short)) continue;
      const double reach = (goal_offset - start_offset) / speed_on(start, now) + changes * kLaneChangeCostS;
      if (!best || reach < best->reach) best = Best{reach, {lane->id, false}, true};
    }
  }
  if (!best) return std::nullopt;
  Route r;
  r.cost_s = best->reach;
  if (best->direct) {
    r.lanes.push_back(&start);
    if (best->state.first != start_lane) {
      r.lanes.push_back(&lanes_.at(best->state.first));
      r.links.push_back(nullptr);
    }
  } else {
    State at = best->state;
    while (at != kStart) {
      r.lanes.push_back(&lanes_.at(at.first));
      const Back& b = back.at(at);
      r.links.push_back(b.link);
      at = b.previous;
    }
    r.lanes.push_back(&start);
    std::reverse(r.lanes.begin(), r.lanes.end());
    std::reverse(r.links.begin(), r.links.end());
  }
  // length: the first road from the start, whole roads between, the last up to the goal; a junction adds its turn path
  double length = 0;
  const std::string* road_of = nullptr;
  for (size_t i = 0; i < r.lanes.size(); ++i) {
    if (!road_of || *road_of != r.lanes[i]->road) {
      length += i == 0 ? r.lanes[i]->length - start_offset : r.lanes[i]->length;
      road_of = &r.lanes[i]->road;
    }
    if (i < r.links.size() && r.links[i]) length += r.links[i]->length;
  }
  length -= r.lanes.back()->length - goal_offset;
  r.length_m = length;
  return r;
}

}  // namespace parallax
