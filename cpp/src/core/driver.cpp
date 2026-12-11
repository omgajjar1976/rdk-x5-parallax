#include "parallax_car/driver.hpp"

#include <algorithm>
#include <cmath>

#include "parallax_car/car.hpp"
#include "parallax_car/lane_change.hpp"
#include "parallax_car/numeric.hpp"
#include "parallax_car/replan.hpp"
#include "parallax_car/stereo_geom.hpp"

namespace parallax {

namespace {
constexpr double kIndicateM = 30.0;  // the turn indicator starts this far before the stop line
constexpr double kRoiPredictedWiden =
    1.7;  // the regions the perception reads are this much larger while the line is only predicted
constexpr double kHoldSpeedMps =
    3.5;  // the most the car drives on the remembered lane alone (the camera sees nothing to confirm it)
constexpr double kPlausibleC0M = 4.0,
                 kPlausibleC1 =
                     0.45;  // a lane further to the side than 4 m or pointing 25 degrees off the car's way is not one
constexpr int kDistrustFrames =
    3;  // camera lanes in a row that differ from the memory before the camera is called wrong
constexpr double kGoalDecel = 2.0;    // braking to the destination: as gentle as at a stop line
constexpr double kPlaceMinMps = 0.3;  // the map path follows the camera's lane fit only while the car moves
}  // namespace
namespace {
using nlohmann::json;
constexpr double kLightUnseenS = 5.0;  // waiting this long without any light: say so
constexpr double kLightRecentS = 1.5;  // a light seen this recently counts towards believing a stop line
constexpr double kOdomFreshS = 0.5;

template <typename T>
json or_null(const std::optional<T>& v) {
  return v ? json(*v) : json(nullptr);
}
json rounded(const std::optional<double>& v, int digits) { return v ? json(round_to(*v, digits)) : json(nullptr); }
template <typename Container>
json rounded_list(const Container& values, int digits) {
  json out = json::array();
  for (double v : values) out.push_back(round_to(v, digits));
  return out;
}
// easing off for a red the timetable says will turn green: arrive just after it does, never slower than kGlideMinMps
constexpr double kGlideFromM = 8.0, kGlideMinMps = 2.5, kGlideAfterS = 1.0;
constexpr double kReplanWithinM = 10.0;  // a timetable received this soon after setting off still replans the route
}  // namespace

void Driver::make_guide(const SignalTiming* timing, std::optional<double> t0) {
  if (set_.map_file == "none" || set_.route_from == "none" || set_.route_to == "none") return;
  const auto split = [](const std::string& text) {
    const size_t comma = text.find(',');
    return std::make_pair(text.substr(0, comma), std::stod(text.substr(comma + 1)));
  };
  const auto [lane, offset] = split(set_.route_from);
  const auto [road, goal] = split(set_.route_to);
  if (!map_) map_ = std::make_unique<RouteMap>(RouteMap::load(set_.map_file));
  RouteConditions conditions{timing, t0, nullptr};
  conditions.keep_lane = !set_.lane_change;  // a car that cannot change lanes keeps its own; one that can never turns round
  conditions.no_uturn = set_.lane_change;
  const auto route = map_->route(lane, offset, road, goal, conditions);
  if (!route) return;
  if (timing && !set_.lane_change)  // the car does not change lanes: a replanned route that needs it is no route
    for (const MapLink* link : route->links)
      if (!link) return;
  guide_.emplace(*route, offset, goal);
  goal_ = guide_->goal();
}

void Driver::traffic(const std::string& text, double) {
  if (text == traffic_text_) return;
  std::map<std::string, double> speeds;
  try {
    const json parsed = json::parse(text);  // named: items() of a temporary reads freed memory
    for (const auto& [road, v] : parsed.items()) speeds[road] = v.get<double>();
  } catch (const std::exception&) {
    return;
  }
  traffic_text_ = text;
  if (speeds == speeds_) return;
  speeds_ = std::move(speeds);
  if (guide_ && replan_for_.empty()) replan_for_ = "traffic";
}

void Driver::destination(const std::string& text, double) {
  const size_t comma = text.find(',');
  if (comma == std::string::npos || !guide_) return;
  std::pair<std::string, double> goal{text.substr(0, comma), 0.0};
  try {
    goal.second = std::stod(text.substr(comma + 1));
  } catch (const std::exception&) {
    return;
  }
  bool known = false;
  for (const auto& [id, lane] : map_->lanes()) known = known || lane.road == goal.first;
  if (!known || goal == goal_) return;
  goal_ = goal;
  replan_for_ = "destination";
}

void Driver::replan_now(double now) {
  if (replan_for_.empty() || !junction_ ||
      (junction_->stage() != Stage::kApproach && junction_->stage() != Stage::kDone))
    return;
  std::optional<Guide> fresh;
  const RouteConditions conditions{timing_ ? &*timing_ : nullptr, now, &speeds_};
  const bool force = replan_for_ == "lane";  // the route needed a lane change that could not be made: the old route cannot be driven
  switch (replan(*map_, *guide_, junction_->odometer(), junction_->last_line(), goal_, conditions, fresh,
                 set_.lane_change && changes_ok_, force)) {
    case Replanned::kLater:
      return;
    case Replanned::kNoRoute:
      route_note_ = "no route for the " + replan_for_;
      break;
    case Replanned::kKeep:
      route_note_ = "kept the route (" + replan_for_ + ")";
      break;
    case Replanned::kNew:
      guide_.emplace(std::move(*fresh));
      route_note_ = "new route (" + replan_for_ + ")";
      break;
  }
  replan_for_.clear();
}

std::optional<double> Driver::glide(double now) const {
  const auto said = told(now);
  if (!junction_ || !said || said->colour != "red" || junction_->stage() != Stage::kApproach || junction_->rolling())
    return std::nullopt;
  const auto& approach = junction_->approach();
  const auto line = approach.line() ? approach.line() : approach.expected();  // the map's, from far off
  if (!line) return std::nullopt;
  const double room = *line - junction_->odometer() - car::kFrontM - 0.5;  // 0.5 m: the gap left to the line
  if (room < kGlideFromM) return std::nullopt;
  const double wanted = room / (said->left + kGlideAfterS);
  if (wanted < kGlideMinMps) return std::nullopt;
  return wanted;
}

json Driver::map_status() const {
  if (!guide_ || !junction_) return nullptr;
  const auto here = map_position(*guide_, junction_->odometer(), junction_->last_line());
  if (!here) return nullptr;
  const auto [lane, offset] = *here;
  std::vector<std::string> roads = guide_->route().roads();
  const auto at_road = std::find(roads.begin(), roads.end(), lane->road);
  if (at_road != roads.end()) roads.erase(roads.begin(), at_road);
  const Point2 at = along(lane->shape, offset);
  return {{"at", {std::round(at[0] * 10) / 10, std::round(at[1] * 10) / 10}},
          {"road", lane->road},
          {"route", roads},
          {"goal", {goal_.first, goal_.second}},
          {"note", route_note_.empty() ? json(nullptr) : json(route_note_)}};
}

void Driver::signal_plan(const std::string& text, double now) {
  if (text == plan_text_) return;
  try {
    timing_ = SignalTiming::from_json_text(text);
  } catch (const std::exception&) {
    return;
  }
  plan_text_ = text;
  if (guide_ && guide_->index() == 0 && (!junction_ || junction_->odometer() < kReplanWithinM))
    make_guide(&*timing_, now);
}

std::optional<SignalTiming::State> Driver::told(double t) const {
  if (!timing_ || !guide_) return std::nullopt;
  const GuideStep* step = guide_->current();
  if (!step) return std::nullopt;
  return timing_->state(step->lane->to, step->lane->road, step->dir, t);
}

Driver::Driver(const Settings& settings) : set_(settings), map_heads_(parse_map_heads(settings.signal_heads)) {
  make_guide(nullptr, std::nullopt);
  if (set_.stop_line) junction_ = std::make_unique<Crossing>();
  if (set_.use_lidar) lidar_ = std::make_unique<Guard>();
}

bool Driver::camera(double fx, double fy, double cx, double cy, int height) {
  if (planner_ || !(fx > 0)) return false;
  planner_ = std::make_unique<Planner>(fx, fy, cx, height, set_.cruise_mps, set_.cam_height_m, cy);
  return true;
}

void Driver::stereonet_depth(int64_t key, const cv::Mat& depth_mm) {
  const auto same = std::find_if(depths_.begin(), depths_.end(), [&](const auto& d) { return d.first == key; });
  if (same != depths_.end()) same->second = depth_mm.clone();
  else depths_.emplace_back(key, depth_mm.clone());
  while (depths_.size() > 4) depths_.pop_front();
}

void Driver::lidar_scan(const std::vector<Point>& points, double stamp, double now) {
  if (!lidar_) return;
  std::optional<LaneFit> fit;
  Path path;
  if (held()) {
    path = junction_->path_ahead();  // through the junction on the map (or across to the next lane): look along it
    if (path.empty()) fit = junction_->virtual_lane();
  } else if (set_.steer) {
    fit = lane_in_use(now, stamp);
  }
  lidar_->see(nearest(points, fit, path), now, speed_);
}

void Driver::side_scan(const std::vector<Point>& points, double now) {
  if (!set_.lane_change || !map_) return;
  side_t_ = now;
  for (int i = 0; i < 2; ++i) {
    const int side = i == 0 ? 1 : -1;
    side_clear_[static_cast<size_t>(i)] = side_blocked(points, side, 5.375) ? 0 : std::min(side_clear_[static_cast<size_t>(i)] + 1, 1000);
  }
}

void Driver::odometry(double x, double y, double heading, double speed, double now) {
  if (junction_ && odom_) {
    const double dx = x - odom_->x, dy = y - odom_->y;
    const double ds = dx * std::cos(heading) + dy * std::sin(heading);
    const double turned = std::atan2(std::sin(heading - odom_->heading), std::cos(heading - odom_->heading));
    junction_->move_by(ds, turned, speed);
  }
  odom_ = Odom{x, y, heading};
  odom_t_ = now;
}

void Driver::speedometer(double speed, double now) {
  // without fresh odometry the junction's position comes from the speed and the commanded steering
  if (junction_ && now - odom_t_ > kOdomFreshS && speed_t_ && 0 < now - *speed_t_ && now - *speed_t_ < kOdomFreshS)
    junction_->move(speed, angle_, now - *speed_t_);
  speed_t_ = now;
  speed_ = speed;
  if (planner_) planner_->odometry(now, speed);
}

void Driver::lane_seen(const LaneMessage& lane, double now) {
  if (junction_ && speed_t_) {
    const double age = std::max(0.0, now - lane.stamp);
    stop_seen_ = lane.stop;
    if (junction_->stage() == Stage::kApproach)
      junction_->approach().see(stop_seen_, junction_->odometer() - speed_ * age, lane.stamp,
                                lane.stamp - light_t_ < kLightRecentS);
    junction_->see_arm(lane.arm);
    const bool was_crossing = junction_->stage() == Stage::kCrossing;
    if (junction_->changing()) {
      change_debug_ = {{"driven", round_to(junction_->change_driven(), 1)}, {"agree", junction_->change_agree()}};
      if (lane.fit) change_debug_["cam"] = {round_to((*lane.fit)[0], 2), round_to((*lane.fit)[1], 3)};
      const LaneFit v = junction_->virtual_lane();
      change_debug_["held"] = {round_to(v[0], 2), round_to(v[1], 3)};
    }
    junction_->see_lane(lane.fit);
    if (junction_->take_change_done()) lane_change_done(now);
    if (was_crossing && junction_->stage() == Stage::kDone) {
      memory_.clear();  // the lane remembered is the one before the junction: the camera's new lane is not to be judged
                        // by it
      differing_ = 0;
      if (guide_) guide_->advance();  // that junction movement is complete
      changes_ok_ = true;             // a lane change that could not be made was on the road just left
    }
  }
  const bool plausible = lane.fit && std::abs((*lane.fit)[0]) <= kPlausibleC0M &&
                         std::abs((*lane.fit)[1]) <= kPlausibleC1 &&
                         std::abs((*lane.fit)[1] + 20.0 * (*lane.fit)[2]) <= 1.3 * kPlausibleC1;
  if (plausible) {  // (an implausible fit is not a lane: as if the camera saw none, the memory if it has one steers)
    if (!(junction_ && junction_->changing())) verify_lane(*lane.fit, now);  // (the lane moves under the car while it changes lanes)
    lane_ = StampedLane{*lane.fit, lane.stamp};
    see_pose(*lane.fit, now);
  }
  // the lane message of a standing car may carry no fit (the lines are under the bonnet): the last lane seen is the one
  // it stands in
  if (junction_ && speed_t_ && guide_) place_map_path(lane_ ? std::optional<LaneFit>(lane_->fit) : std::nullopt, now);
}

void Driver::see_pose(const LaneFit& fit, double now) {
  // The approach's lane fits, for the car's pose in its lane (LanePose); dropped once the junction is crossed.
  if (!junction_ || !guide_) return;
  if (junction_->stage() == Stage::kApproach) {
    const Approach& approach = junction_->approach();
    if (const auto line = approach.line() ? approach.line() : approach.expected())
      pose_.see(*line - junction_->odometer(), fit, pose(now));
  } else if (junction_->stage() == Stage::kCrossing || junction_->stage() == Stage::kDone) {
    pose_.clear();
  }
}

std::optional<LaneMemory::Pose> Driver::pose(double now) const {
  if (!odom_ || now - odom_t_ > kOdomFreshS) return std::nullopt;
  return LaneMemory::Pose{odom_->x, odom_->y, odom_->heading};
}

void Driver::verify_lane(const LaneFit& fit, double now) {
  // Double verification: the camera's lane against the one the odometry carried on from the last trusted lane. They
  // agree: the camera's becomes the remembered lane. They differ by more than kDistrustM: not remembered, and after
  // kDistrustFrames of them not steered by, until the memory runs out, when the camera is taken as the truth again.
  const auto here = pose(now);
  if (!here) return;
  const auto remembered = memory_.predict(*here, now);
  if (remembered && std::abs(LaneMemory::differs(fit, *remembered)) > LaneMemory::kDistrustM) {
    ++differing_;
    return;
  }
  differing_ = 0;
  memory_.anchor_at(fit, *here, now);
}

std::optional<LaneFit> Driver::lane_in_use(double now, std::optional<double> stamp) const {
  std::optional<LaneFit> camera;
  if (stamp) camera = lane_for(lane_, *stamp);
  else if (lane_ && now - lane_->stamp <= 1.0) camera = lane_->fit;
  if (camera && differing_ < kDistrustFrames) {
    lane_source_ = "camera";
    return camera;
  }
  const auto here = pose(now);
  if (here) {
    if (const auto remembered = memory_.predict(*here, now)) {
      lane_source_ = "map hold";
      return remembered;
    }
  }
  lane_source_ = "camera";
  return camera;  // (a distrusted camera lane is the truth again once the memory has run out)
}

void Driver::expect_line() {
  // Tell the junction where the map puts the next stop line, so that the car still stops when the paint is hidden (a
  // car ahead covers it). Once per junction.
  if (!guide_ || (junction_->stage() != Stage::kApproach && junction_->stage() != Stage::kDone) ||
      junction_->line_expected())
    return;
  if (const auto line = guide_->expected_line(junction_->odometer(), junction_->last_line()))
    junction_->expect_line(*line);
}

void Driver::place_map_path(const std::optional<LaneFit>& fit, double now) {
  const GuideStep* step = guide_->current();
  const auto line = junction_->approach().known(junction_->odometer());
  if ((junction_->stage() != Stage::kApproach && junction_->stage() != Stage::kWaiting) || !step || !line || !fit)
    return;
  if (step->lane->stop_back_m <= 0) return;
  if (junction_->has_map_path() && speed_ < kPlaceMinMps)
    return;  // standing: the placement made as the car came to the line stays
  const auto [points, half] = Guide::path(*step, *line - junction_->odometer(), pose_.fit(*fit, pose(now)));
  junction_->see_map_path(points, half);
}

void Driver::detections(int64_t key, double stamp, const std::vector<Detection>& found, double now) {
  if (!planner_) return;
  const std::vector<Obj> objs = checked_objects(key, found);
  if (junction_) read_light(found, stamp);
  const double previous = arrived_ ? (*arrived_)[0] : now;
  arrived_ = std::array<double, 3>{now, now - stamp, now - previous};
  if (set_.steer) {  // "in our lane" follows the bend the car is steering into
    std::optional<LaneFit> fit =
        held() ? std::optional<LaneFit>(junction_->virtual_lane()) : lane_in_use(now, stamp);
    planner_->set_lane(fit);
    planner_->set_path(held() ? junction_->path_ahead() : std::vector<std::array<double, 2>>{});
  }
  planner_->see(objs, stamp, now);
  json list = json::array();
  for (const Obj& o : objs) {
    list.push_back({o.cls,
                    {static_cast<int>(o.box[0]), static_cast<int>(o.box[1]), static_cast<int>(o.box[2]),
                     static_cast<int>(o.box[3])},
                    std::isfinite(o.z) ? json(round_to(o.z, 2)) : json(nullptr)});
  }
  log_det_ = {{"stamp", round_to(stamp, 3)}, {"arrived", round_to(now, 3)}, {"objs", list}};
}

// the detections as planner objects, near distances checked against StereoNet when that is on
std::vector<Obj> Driver::checked_objects(int64_t key, const std::vector<Detection>& found) {
  const double gate = set_.net_check_m;
  cv::Mat depth;
  for (const auto& d : depths_)
    if (d.first == key) depth = d.second;
  if (gate != 0.0 && !found.empty()) {
    ++net_seen_[0];
    net_seen_[1] += depth.empty() ? 0 : 1;
  }
  std::vector<Obj> objs;
  for (const Detection& d : found) {
    const double z = gate != 0.0 ? nearer_check(d.z, depth, d.box.data(), gate) : d.z;
    net_seen_[2] += z < d.z ? 1 : 0;
    objs.push_back({d.cls,
                    {static_cast<double>(d.box[0]), static_cast<double>(d.box[1]), static_cast<double>(d.box[2]),
                     static_cast<double>(d.box[3])},
                    z});
  }
  return objs;
}

std::optional<int> Driver::map_reading(const std::vector<Head>& heads) const {
  std::vector<MapHead> from_map;
  const std::vector<MapHead>* wanted = &map_heads_;
  if (map_heads_.empty() && guide_) {  // no setting: the map's entry for the lane the route takes into this junction
    if (const GuideStep* step = guide_->current()) {
      from_map = parse_map_heads(step->dir == "l" || step->dir == "L" ? step->lane->heads_l : step->lane->heads_s);
      wanted = &from_map;
    }
  }
  if (wanted->empty() || !junction_ || !junction_->approach().line() || !lane_) return std::nullopt;
  const double line_x = *junction_->approach().line() - junction_->odometer();  // ahead of the rear axle
  const Planner& p = *planner_;
  LaneFit fit = lane_->fit;
  if (guide_) {
    if (const GuideStep* step = guide_->current()) fit = Guide::map_fit(*step, line_x, lane_->fit);
  }
  return heads_of_ours(heads, expected_heads(*wanted, line_x, fit, p.fx(), p.fy(), p.cx(), p.cy()));
}

void Driver::read_light(const std::vector<Detection>& found, double stamp) {
  std::vector<Head> heads;
  for (const Detection& d : found)
    if (d.lamp) heads.push_back({d.box, static_cast<int>(*d.lamp)});
  const double centre_x = planner_->cx();
  int over = 0, reading = 0;
  if (const std::optional<int> mapped = map_reading(heads)) {
    reading = *mapped;  // the map lists the heads that count, overhead ones too: no separate veto
  } else {              // no map entry (or no line or lane yet): every upright head must agree
    over = overhead_colour(heads, centre_x);
    reading = straight_signal(heads, centre_x);
  }
  std::optional<Crossing::Told> said;
  if (const auto s = told(stamp)) said = Crossing::Told{s->colour == "green", s->left};
  junction_->see_signal(signal_.see(reading, stamp, over), over, stamp, said);
  if (!heads.empty()) light_t_ = stamp;
  lamps_ = std::move(heads);
}

// The route moves to the next lane on this road (a turn needs it): start when the road ahead has room and the lane beside and behind is free.
// Too late for it: the route is planned again to keep the lane (a turn round the block instead of a turn across).
void Driver::maybe_change_lane(double now) {
  if (!set_.lane_change || !junction_ || !guide_ || !map_ || !set_.steer) return;
  if (junction_->changing() || junction_->stage() != Stage::kApproach) return;
  const auto here = map_position(*guide_, junction_->odometer(), junction_->last_line());
  if (!here) return;
  const auto& [lane, offset] = *here;
  const MapLane* target = guide_->change_needed(*lane);
  if (!target) {
    change_note_.clear();
    return;
  }
  const double room = lane->length - lane->stop_back_m - offset;
  if (room < kChangeAbortM) {  // too late to start one
    changes_ok_ = false;
    replan_for_ = "lane";
    change_note_ = "no room to change lane";
    return;
  }
  const int side = target->index > lane->index ? 1 : -1;
  change_note_ = "waiting to change lane";
  if (now - side_t_ > 0.5) return;  // no side LiDAR heard: never change
  if (side_clear_[side > 0 ? 0 : 1] < kSideClearScans) return;
  if (planner_ && planner_->mode() == Mode::kStopWait) return;  // standing for something: not now
  const auto fit = lane_in_use(now);
  if (!fit || lane_source_ == "map hold") return;  // the lane is measured by the camera
  if (junction_->start_change(change_path(*fit, side, lane->width), lane->width / 2)) change_note_ = "changing lane";
}

// The camera's lane agrees with where the S led the car: the car is in the next lane. Its memory and route are of that lane from here.
void Driver::lane_change_done(double now) {
  memory_.clear();
  differing_ = 0;
  pose_.clear();
  change_note_.clear();
  if (!guide_ || !junction_) return;
  const auto here = map_position(*guide_, junction_->odometer(), junction_->last_line());
  if (!here) return;
  const MapLane* target = guide_->change_needed(*here->first);
  if (target) guide_.emplace(guide_->after_change(*target, here->second, junction_->odometer()));
  (void)now;
}

std::pair<Command, json> Driver::step(double now) {
  if (junction_) {
    if (guide_) replan_now(now);
    maybe_change_lane(now);
    expect_line();
  }
  const Decision decision = planner_->decide(now);
  double speed = decision.speed, angle = 0.0;
  std::string reason = decision.reason;
  const std::optional<double> cap = junction_ ? junction_->speed_cap() : std::nullopt;
  steer(now, speed, reason, angle, cap);
  limit(now, speed, reason, cap);
  angle_ = angle;
  const Command command{speed, angle, reason};
  json state = status(now, command, decision.gap, cap);
  return {command, std::move(state)};
}

void Driver::steer(double now, double& speed, std::string& reason, double& angle,
                   const std::optional<double>& cap) const {
  angle = 0.0;
  if (!set_.steer) return;
  std::optional<double> found;
  if (held()) {                                                            // no paint to see: follow the held line
    lane_source_ = "camera";                                               // (the path is the lane: no hold speed)
    found = junction_->path_steering(speed_);                              // the map's path: pure pursuit on it
    if (!found) found = steering(junction_->virtual_lane(), 0.0, speed_);  // a painted straight lane held instead
    if (reason == "clear" || reason == "cruise") reason = junction_->changing() ? "lane change" : "crossing junction";
  } else {
    const auto fit = lane_in_use(now);
    if (fit) found = steering(*fit, 0.0, speed_);
    if (fit && lane_source_ == "map hold" && (reason == "clear" || reason == "cruise")) reason = "lane hold";
  }
  if (found) {
    angle = *found;
  } else if (!cap) {
    speed = 0.0;
    reason = "no lane";
  }  // else: the paint ends before the stop line, hold straight for those last metres
}

// the junction and the LiDAR may only lower the speed; a junction's full stop is named even at speed 0
std::optional<double> Driver::goal_cap() const {
  // The most the car may drive to stop at the route's destination, or nothing while it is not the next place to stop
  // at.
  if (!guide_ || !junction_) return std::nullopt;
  const auto goal = guide_->goal_position(junction_->last_line());
  if (!goal) return std::nullopt;
  const double remaining = *goal - junction_->odometer();
  return remaining < 0.15 ? 0.0 : std::sqrt(2 * kGoalDecel * remaining);
}

// From kIndicateM before the stop line of a turn until the crossing is done.
std::string Driver::indicator() const {
  if (!junction_ || !guide_) return "off";
  const GuideStep* step = guide_->current();
  if (!step || (step->dir != "l" && step->dir != "L" && step->dir != "r" && step->dir != "R")) return "off";
  const Stage stage = junction_->stage();
  if (stage == Stage::kApproach) {
    const auto left = junction_->approach().remaining(junction_->odometer());
    if (!left || *left > kIndicateM) return "off";
  } else if (stage != Stage::kWaiting && stage != Stage::kCrossing) {
    return "off";
  }
  return step->dir == "l" || step->dir == "L" ? "left" : "right";
}

void Driver::limit(double now, double& speed, std::string& reason, const std::optional<double>& cap) const {
  if (cap && (*cap < speed || *cap == 0.0)) {
    speed = *cap;
    reason = junction_->stage() == Stage::kLost       ? "no lane"
             : junction_->stage() == Stage::kCrossing ? "turn"
                                                      : "stop line";
    if (junction_->stage() == Stage::kWaiting && now - light_t_ > kLightUnseenS) reason = "no light visible";
  }
  if (set_.lane_change && change_note_ == "waiting to change lane" && speed > kChangeWaitMps) {  // keeps the road for the change
    speed = kChangeWaitMps;
    reason = "waiting to change lane";
  }
  if (junction_ && junction_->changing()) {  // across to the next lane: slowly, as the S's sideways acceleration allows
    const double allowed = std::min(kChangeSpeedMps, junction_->curve_speed_cap().value_or(kChangeSpeedMps));
    if (allowed < speed) {
      speed = allowed;
      reason = "lane change";
    }
  }
  if (const auto slow = glide(now); slow && *slow < speed) {
    speed = *slow;
    reason = "timing";
  }
  if (set_.steer && lane_source_ == "map hold" && kHoldSpeedMps < speed) {
    speed = kHoldSpeedMps;
    reason = "lane hold";
  }
  if (const auto goal = goal_cap(); goal && (*goal < speed || *goal == 0.0)) {
    speed = *goal;
    reason = *goal == 0.0 ? "arrived" : "destination";
  }
  if (lidar_) {
    const Guard::Cap lidar = lidar_->speed_cap(now, speed_);
    if (lidar.speed < speed) {
      speed = lidar.speed;
      reason = lidar.why;
    }
  }
}

json Driver::head_rois() const {
  // Where the map puts our heads in the picture now, for the perception to read directly (read_region); null away from
  // a junction's line, without a map entry, a lane or the camera.
  if (!junction_ || !planner_ || !lane_ ||
      (junction_->stage() != Stage::kApproach && junction_->stage() != Stage::kWaiting))
    return nullptr;
  std::vector<MapHead> wanted = map_heads_;
  if (wanted.empty() && guide_) {
    if (const GuideStep* step = guide_->current())
      wanted = parse_map_heads(step->dir == "l" || step->dir == "L" ? step->lane->heads_l : step->lane->heads_s);
  }
  const auto line = junction_->approach().known(junction_->odometer());
  if (wanted.empty() || !line) return nullptr;
  const double line_x = *line - junction_->odometer();
  LaneFit fit = lane_->fit;
  if (guide_) {
    if (const GuideStep* step = guide_->current()) fit = Guide::map_fit(*step, line_x, lane_->fit);
  }
  const Planner& p = *planner_;
  const double wide =
      junction_->approach().line()
          ? 1.0
          : kRoiPredictedWiden;  // a line only predicted from the map can be 1.3 m off: so can the heads' places
  json out = json::array();
  for (const ExpectedHead& e : expected_heads(wanted, line_x, fit, p.fx(), p.fy(), p.cx(), p.cy()))
    if (e.mine && e.u > 0 && e.u < 2 * p.cx() && e.v > 0 && e.v < 2 * p.cy())
      out.push_back({round_to(e.u, 1), round_to(e.v, 1), round_to(e.w * wide, 1), round_to(e.h * wide, 1)});
  return out;
}

json Driver::held_line() const {
  // across to the next lane, past the middle of the S: the camera's tracker holds the old lane's paint; it starts again from the new lane
  if (junction_ && junction_->changing() && junction_->change_driven() >= kChangeLenM * 0.5)
    return rounded_list(junction_->virtual_lane(), 3);
  if (!(junction_ && junction_->has_line() && crossing())) return nullptr;
  return rounded_list(junction_->virtual_lane(), 3);
}

std::optional<Stage> Driver::junction_stage() const {
  return junction_ ? std::optional<Stage>(junction_->stage()) : std::nullopt;
}

json Driver::status(double now, const Command& command, double gap, const std::optional<double>& cap) {
  const bool odom_fresh = odom_ && now - odom_t_ < kOdomFreshS;
  std::optional<double> stop_line;
  if (junction_ && junction_->stage() == Stage::kApproach && cap)
    stop_line = round_to(junction_->approach().remaining(junction_->odometer()).value(), 2);

  json lidar = nullptr;
  if (lidar_ && lidar_->has_scanned())
    lidar = {{"gap", rounded(lidar_->gap(), 2)},
             {"y", rounded(lidar_->y(), 2)},
             {"object_speed", rounded(lidar_->object_speed(), 1)}};
  json lane = nullptr;
  if (lane_) lane = rounded_list(lane_->fit, 4);
  json lamps = nullptr;
  if (lamps_) {
    lamps = json::array();
    for (const Head& h : *lamps_) lamps.push_back({h.box[0], h.box[1], h.box[2], h.box[3], h.colour});
  }
  json near = nullptr;
  if (const auto& n = planner_->nearest()) near = {n->cls, n->box, or_null(n->measured_z), n->why};

  json out = {
      {"t", round_to(now, 3)},
      {"state", to_string(planner_->mode())},
      {"reason", command.reason},
      {"speed", round_to(command.speed, 2)},
      {"gap", std::isfinite(gap) ? json(round_to(gap, 2)) : json(nullptr)},
      {"steer", round_to(command.steer, 4)},
      {"lane", lane},
      {"crossing", planner_->crossing_count()},
      {"lidar", lidar},
      {"junction", junction_ ? json(to_string(junction_->stage())) : json(nullptr)},
      {"odom", odom_fresh ? rounded_list(std::array<double, 3>{odom_->x, odom_->y, odom_->heading}, 3) : json(nullptr)},
      {"held", held_line()},
      {"heads", head_rois()},
      {"indicator", indicator()},
      {"lane_change_debug", change_debug_},
      {"lane_change", junction_ && junction_->changing() ? json("moving") : change_note_.empty() ? json(nullptr) : json(change_note_)},
      {"map", map_status()},
      {"signal", told(now) ? json::array({told(now)->colour, std::round(told(now)->left * 10) / 10}) : json(nullptr)},
      {"light", junction_ ? json(lamp_name(signal_.state())) : json(nullptr)},
      {"lamps", lamps},
      {"stop_seen", or_null(stop_seen_)},
      {"stop_line", or_null(stop_line)},
      {"net", set_.net_check_m != 0.0 ? json(net_seen_) : json(nullptr)},
      {"near", near},
      {"det", log_det_},
      {"res", arrived_ ? rounded_list(*arrived_, 3) : json(nullptr)},
  };
  log_det_ = nullptr;
  return out;
}

}  // namespace parallax
