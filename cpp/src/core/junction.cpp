#include "parallax_car/junction.hpp"
#include "parallax_car/lane_change.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "parallax_car/car.hpp"
#include "parallax_car/signal_timing.hpp"

namespace parallax {
namespace {
constexpr double kStopMarginM = 0.5, kStopDecel = 2.0;  // gap left to the line; gentle braking
constexpr double kAgreeM = 0.8, kAgreeS = 1.0;          // sightings must put the line at the same place
constexpr int kSightingsWithoutLight = 4;
// this many in a row that agree with each other but not with the held line move it (a line first seen far off can be
// held 1.5 m wrong); farther from it than this is other paint
constexpr int kReseatSightings = 4;
constexpr double kReseatWithinM = 3.0;
constexpr double kMapLineWithinM = 2.5;  // the map's line is at most 1.3 m out (measured): paint farther from it is not the stop line
constexpr double kExpectUncertainM =
    1.5;  // a line only predicted from the map can be this far off (1.3 m measured): the car stops this much short
constexpr double kExpectFromM =
    12.0;  // the map's stop line brakes the car only this close: the camera's own sighting normally comes first
constexpr int kConfirm = 4;     // equal results in a row before a light state is believed
constexpr double kHoldS = 0.5;  // a state survives this long without a full reading
constexpr size_t kArmKept = 40;
constexpr double kPathLookaheadS =
    1.2;  // the steering aims this many seconds of driving ahead on the held path (plus 2 m, between 4 and 10 m)
constexpr double kPathAheadM =
    18.0;  // how much of a held path is fitted as the lane to steer by (the steering looks 7-12 m ahead)
constexpr size_t kArmNeeded = 8;  // straight-line readings before the car may leave the line
constexpr double kHandoverFromM = 30.0, kCrossMaxM = 60.0, kRearmM = 25.0;
constexpr double kChangeDoneByLineM = 8.0;  // a lane change whose S is driven is over this near the stop line
constexpr int kHandoverCount = 5;
constexpr double kHandoverAfterTurnM =
    8.0;  // after a turn the camera's lane may take over this far past the end of the turn's bend
constexpr double kTurnSettledRad =
    0.08;  // the path has finished its bend when its heading is this close to its final heading
constexpr double kTurnMinRad = 45.0 * M_PI / 180.0;
constexpr double kRearmLineM =
    45.0;  // ready for the next junction this far before its predicted line, whatever the distance since the last one
constexpr double kTurnLateralMps2 = 0.8;  // the sideways acceleration a bend of the held path may ask of the car (a 7 m
                                          // turn: 2.7 m/s; at 3.7 m/s the car ran 4 m wide)
constexpr int kTurnLookM = 15,
              kTurnBaseM =
                  3;  // the bend is read this far ahead, from points this far apart (the path: a point a metre)
constexpr double kTurnMinMps = 1.5;
constexpr double kHandoverSidewaysM = 3.5,
                 kHandoverHeading = 0.1;  // the camera's lane may lie this far to the side of the held path
// (odometry drifts in a turn: 1.6 m after a right turn, 6 Dec) and must point the same way within this (rad)
constexpr double kDefaultAmberS = 3.0;                // an amber lasts about this long until one has been watched
constexpr double kAmberMinS = 1.0, kAmberMaxS = 8.0;  // a watched amber outside this is not a whole amber
constexpr double kEmergencyDecel =
    4.5;  // the hardest the car brakes for a light that turned too late for a comfortable stop (m/s2)
constexpr double kHoldLightS = 0.6;  // a state survives this long without a reading
constexpr size_t kAmbersKept = 5;
constexpr double kGreenRollS =
    1.5;  // a green read this long, continuously, lets the car roll through the line without stopping first
constexpr double kRollMarginM =
    1.0;  // beyond the distance it takes to stop: too close to stop is committed, whatever the light does
constexpr double kCommitPastLineM =
    2.0;                         // a car this far past the line is in the junction: it clears it, whatever the light
constexpr double kFreshS = 3.0;  // a green counts only this soon after a red
}  // namespace

void Approach::see(const std::optional<double>& distance, double odometer_then, double t, bool signal_seen) {
  if (!distance) return;
  double at = odometer_then + *distance;
  if (expected_ && std::abs(at - *expected_) > kMapLineWithinM) return;
  if (line_) {
    if (std::abs(at - *line_) < kAgreeM) {
      *line_ += 0.3 * (at - *line_);  // refine
      last_.reset();
      count_ = 0;
      return;
    }
    if (std::abs(at - *line_) >= kReseatWithinM) return;
  }
  if (last_ && t - last_->second <= kAgreeS && std::abs(at - last_->first) < kAgreeM) {
    ++count_;
    at = (at + last_->first) / 2;
  } else {
    count_ = 1;
  }
  last_ = {at, t};
  if (count_ >= (line_ ? kReseatSightings : (signal_seen ? 2 : kSightingsWithoutLight))) {
    line_ = at;
    last_.reset();
    count_ = 0;
  }
}

std::optional<double> Approach::known(double odometer) const {
  if (line_) return line_;
  if (expected_ && *expected_ - odometer < kExpectFromM) return expected_;
  return std::nullopt;
}

std::optional<double> Approach::remaining(double odometer) const {
  const auto line = known(odometer);
  if (!line) return std::nullopt;
  return *line - odometer - car::kFrontM - kStopMarginM - (line_ ? 0.0 : kExpectUncertainM);
}

std::optional<double> Approach::speed_cap(double odometer, double decel) const {
  const auto r = remaining(odometer);
  if (!r) return std::nullopt;
  return *r < 0.15 ? 0.0 : std::sqrt(2 * decel * *r);
}

int Signal::see(int reading, double t, int overhead) {
  if (state_ == kGreen && (overhead == kRed || overhead == kAmber)) {  // either head not green: withdrawn at once
    state_ = 0;
    count_ = 0;
  }
  if (reading == 0) {
    if (t - t_ > kHoldS) {
      state_ = 0;
      count_ = 0;
    }
    return state_;
  }
  count_ = reading == last_ ? count_ + 1 : 1;
  last_ = reading;
  t_ = t;
  if (reading != state_) state_ = 0;  // anything different: not trusted until confirmed
  if (count_ >= kConfirm) state_ = reading;
  return state_;
}

const char* to_string(Stage stage) {
  switch (stage) {
    case Stage::kApproach:
      return "approach";
    case Stage::kWaiting:
      return "waiting";
    case Stage::kCrossing:
      return "crossing";
    case Stage::kDone:
      return "done";
    case Stage::kLost:
      return "lost";
  }
  return "?";
}

void Crossing::reset() {
  last_line_ = approach_.line();
  enter(Stage::kApproach);
  approach_ = Approach{};
  arm_.clear();
  seen_red_ = false;
  reds_ = 0;
  red_t_ = -1e9;
  line_.reset();
  map_path_.reset();
  path_.clear();
  changing_ = false;
  path_half_ = 0.0;
  start_ = 0.0;
  agree_ = 0;
  handover_m_ = kHandoverFromM;
  rolling_ = emergency_ = false;
  pending_line_.reset();
  watch_ = LightWatch{};
}

void Crossing::move(double speed, double steer, double dt) {
  move_by(speed * dt, speed * dt * std::tan(steer) / car::kWheelbaseM, speed);
}

void Crossing::expect_line(double odometer) {
  if (stage_ == Stage::kDone)
    pending_line_ = odometer;  // still leaving the last one: kept until the car is ready for this
  else approach_.expect(odometer);
}

void Crossing::move_by(double ds, double dth, double speed) {
  th_ += dth;
  x_ += ds * std::cos(th_);
  y_ += ds * std::sin(th_);
  odo_ += ds;
  speed_ = speed;
  // A change begun late reaches the line before the camera has agreed (no paint there): once the S is driven, standing or near the line
  // ends it, so that the route and the path through the junction are those of the new lane
  if (changing_ && change_driven() >= kChangeLenM) {
    const auto left = approach_.remaining(odo_);
    if (speed < 0.1 || (left && *left < kChangeDoneByLineM)) finish_change();
  }
  commit();
  if (stage_ == Stage::kApproach && speed < 0.1) {
    const auto left = approach_.remaining(odo_);
    if (left && *left < 0.5) {
      approach_.adopt_expected();
      enter(Stage::kWaiting);
    }
  }
  if (stage_ == Stage::kDone && (odo_ - start_ > kRearmM || (pending_line_ && *pending_line_ - odo_ < kRearmLineM))) {
    const auto pending = pending_line_;
    reset();
    if (pending) approach_.expect(*pending);
  }
}

void Crossing::see_map_path(const std::vector<std::array<double, 2>>& points, double half) {
  if ((stage_ != Stage::kApproach && stage_ != Stage::kWaiting) || points.empty()) return;
  // kept as a point every metre: the steering aims at points of it, and a drawn lane has vertices tens of metres apart
  std::vector<std::array<double, 2>> dense{points.front()};
  for (size_t i = 0; i + 1 < points.size(); ++i) {
    const double ax = points[i][0], ay = points[i][1], bx = points[i + 1][0], by = points[i + 1][1];
    const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(bx - ax, by - ay) / 1.0)));
    for (int k = 1; k <= n; ++k) dense.push_back({ax + (bx - ax) * k / n, ay + (by - ay) * k / n});
  }
  const double cc = std::cos(th_),
               ss = std::sin(th_);  // kept in the dead-reckoning frame: valid however the car moves on before the green
  for (auto& p : dense) p = {x_ + cc * p[0] - ss * p[1], y_ + ss * p[0] + cc * p[1]};
  map_path_ = std::make_pair(dense, half);
}

void Crossing::see_arm(const std::optional<ArmFit>& line) {
  if (stage_ != Stage::kWaiting || !line) return;
  arm_.push_back(*line);
  if (arm_.size() > kArmKept) arm_.pop_front();
}

// Leave only on a change from red to green that we watched. A green first read more than kFreshS after the last red is
// let go, and amber cancels. The red may come from the overhead head alone; the green may not.
void Crossing::see_signal(int colour, int overhead, double t, const std::optional<Told>& told) {
  watch(colour, overhead, t);
  if (stage_ != Stage::kWaiting) return;
  if (colour == kRed || overhead == kRed) {
    ++reds_;
    seen_red_ = seen_red_ || reds_ >= kConfirm;
    red_t_ = t;
    return;
  }
  if (colour || overhead) reds_ = 0;
  if (colour == kAmber || overhead == kAmber) seen_red_ = false;
  if (colour != kGreen || (told && !told->green) || !(map_path_ || arm_.size() >= kArmNeeded)) return;
  const bool watched = seen_red_ && t - red_t_ <= kFreshS;
  if (watched || (told && told->left >= kMinCrossS)) start_crossing();
}

void LightWatch::see(int colour, int overhead, double t) {
  int state = 0;
  if (colour == kRed || overhead == kRed) state = kRed;
  else if (colour == kAmber || overhead == kAmber) state = kAmber;
  else if (colour == kGreen) state = kGreen;
  if (state == 0) return;
  seen_t_ = t;
  if (state == state_) return;
  if (state_ == kAmber && since_ && t - *since_ >= kAmberMinS && t - *since_ <= kAmberMaxS) {
    ambers_.push_back(t - *since_);  // a whole amber watched: its length
    if (ambers_.size() > kAmbersKept) ambers_.erase(ambers_.begin());
  }
  changes_.push_back({t, state_, state});
  if (changes_.size() > 20) changes_.erase(changes_.begin());
  state_ = state;
  since_ = t;
}

double LightWatch::amber_s() const {
  if (ambers_.empty()) return kDefaultAmberS;
  std::vector<double> v = ambers_;
  std::sort(v.begin(), v.end());
  return v.size() % 2 ? v[v.size() / 2] : (v[v.size() / 2 - 1] + v[v.size() / 2]) / 2;
}

int LightWatch::current(double t) const { return t - seen_t_ <= kHoldLightS ? state_ : 0; }

double LightWatch::for_s(int state, double t) const { return current(t) == state && since_ ? t - *since_ : 0.0; }

double LightWatch::amber_left(double t) const {
  return current(t) == kAmber ? std::max(amber_s() - for_s(kAmber, t), 0.0) : 0.0;
}

void Crossing::watch(int colour, int overhead, double t) {
  watch_.see(colour, overhead, t);
  t_ = t;
}

bool Crossing::rolling_go() {
  const auto r = approach_.remaining(odo_);
  if (!map_path_ || !r) {
    rolling_ = emergency_ = false;
    return false;
  }
  if (watch_.for_s(kGreen, t_) >= kGreenRollS) {
    rolling_ = true;
    emergency_ = false;
    return true;
  }
  if (!rolling_) {
    emergency_ = false;
    return false;
  }
  const double comfortable = speed_ * speed_ / (2 * kStopDecel) + kRollMarginM;
  if (*r > comfortable) {  // the light changed with room to stop: stop
    rolling_ = false;
    return false;
  }
  const double hard = speed_ * speed_ / (2 * kEmergencyDecel);
  const double to_line = std::max(*r + kStopMarginM, 0.0) / std::max(speed_, 0.1);
  if (*r > hard &&
      to_line >
          watch_.amber_left(t_)) {  // it cannot be at the line while the amber lasts, and it can still stop: stop hard
    emergency_ = true;
    return false;
  }
  emergency_ = false;
  return true;  // too close to stop, or in time: committed
}

void Crossing::commit() {
  if ((stage_ != Stage::kApproach && stage_ != Stage::kWaiting) || !map_path_) return;
  const auto line = approach_.known(odo_);
  if (!line) return;
  const double past = odo_ + car::kFrontM - *line;
  if (past >= kCommitPastLineM || (rolling_ && past >= 0.0)) {
    approach_.adopt_expected();
    start_crossing();
  }
}

// Metres into the crossing from which the camera's lane may take over: after a turn of 45 degrees or more,
// kHandoverAfterTurnM past the end of its bend (the dead-reckoned path drifts through a turn and a stop in it);
// otherwise kHandoverFromM. Same as junction.py _handover_after.
static double handover_after(const std::vector<std::array<double, 2>>& path) {
  if (path.size() < 3) return kHandoverFromM;
  std::vector<double> heads;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const double dx = path[i + 1][0] - path[i][0], dy = path[i + 1][1] - path[i][1];
    if (std::hypot(dx, dy) > 1e-6) heads.push_back(std::atan2(dy, dx));
  }
  if (heads.size() < 2) return kHandoverFromM;
  auto turn = [](double a, double b) { return std::atan2(std::sin(a - b), std::cos(a - b)); };
  const double final_heading = heads.back();
  if (std::abs(turn(final_heading, heads.front())) < kTurnMinRad) return kHandoverFromM;
  size_t last = 0;
  for (size_t i = 0; i < heads.size(); ++i)
    if (std::abs(turn(heads[i], final_heading)) > kTurnSettledRad) last = i;  // the last segment still bending
  double end_m = 0.0;
  for (size_t i = 0; i < std::min(last + 2, path.size()) - 1; ++i)
    end_m += std::hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]);
  return std::min(kHandoverFromM, end_m + kHandoverAfterTurnM);
}

bool Crossing::start_change(const std::vector<std::array<double, 2>>& path, double half) {
  if (stage_ != Stage::kApproach || changing_ || !path_.empty() || path.size() < 3) return false;
  const double cc = std::cos(th_), ss = std::sin(th_);  // kept in the dead-reckoning frame, valid however the car moves on
  path_.clear();
  for (const auto& p : path) path_.push_back({x_ + cc * p[0] - ss * p[1], y_ + ss * p[0] + cc * p[1]});
  path_half_ = half;
  changing_ = true;
  change_start_ = odo_;
  agree_ = 0;
  return true;
}

void Crossing::finish_change() {
  path_.clear();
  map_path_.reset();  // placed while the car was still in the old lane
  changing_ = false;
  changed_ = true;
}

// The held S ends: when the camera's lane agrees with where it has led the car, the camera's lane is steered by again.
void Crossing::see_change_lane(const std::optional<LaneFit>& fit) {
  const double driven = odo_ - change_start_;
  if (driven > kChangeLenM + kChangeSettleM + 12.0) {  // never agreed: let go of the path all the same, the lane memory carries on
    finish_change();
    return;
  }
  if (driven < kChangeLenM + kChangeSettleM) {
    agree_ = 0;
    return;
  }
  if (!fit) return;
  const LaneFit v = virtual_lane();
  const bool same = std::abs(centre_y(*fit, 10.0) - centre_y(v, 10.0)) < 1.2 &&
                    std::abs((*fit)[1] + 20.0 * (*fit)[2] - v[1]) < kHandoverHeading;
  agree_ = same ? agree_ + 1 : 0;
  if (agree_ >= kHandoverCount) finish_change();
}

void Crossing::start_crossing() {
  if (changing_) {  // (a change ends before the line, above; if one still ran, the path of the junction takes over)
    changing_ = false;
    changed_ = true;
  }
  if (map_path_) {  // the map's path through the junction, in the dead-reckoning frame
    path_half_ = map_path_->second;
    path_ = map_path_->first;
    handover_m_ = handover_after(path_);
    line_ = Held{x_, y_, th_, path_half_};  // (only to say that a line is held)
    start_ = odo_;
    enter(Stage::kCrossing);
    return;
  }
  double median[3];
  for (int i = 0; i < 3; ++i) {
    std::vector<double> values;
    for (const ArmFit& f : arm_) values.push_back(f[i]);
    std::sort(values.begin(), values.end());
    median[i] = (values[values.size() / 2] + values[(values.size() - 1) / 2]) / 2;
  }
  const double a = median[0], b = median[1], half = median[2];
  const double c = std::cos(th_), s = std::sin(th_);
  // a point of the line and its direction, in the dead-reckoning frame
  line_ = Held{x_ - s * a, y_ + c * a, th_ + std::atan(b), half};
  start_ = odo_;
  enter(Stage::kCrossing);
}

std::optional<double> Crossing::path_steering(double speed) const {
  if (path_.empty()) return std::nullopt;
  const double c = std::cos(th_), s = std::sin(th_);
  std::vector<std::array<double, 2>> pts;
  for (const auto& p : path_) pts.push_back({c * (p[0] - x_) + s * (p[1] - y_), -s * (p[0] - x_) + c * (p[1] - y_)});
  size_t nearest = 0;
  for (size_t i = 1; i < pts.size(); ++i)
    if (std::hypot(pts[i][0], pts[i][1]) < std::hypot(pts[nearest][0], pts[nearest][1])) nearest = i;
  const double lookahead = std::min(std::max(kPathLookaheadS * speed + 2.0, 4.0), 10.0);
  double walked = 0.0;
  std::array<double, 2> target = pts.back();
  bool found = false;
  for (size_t i = nearest; i + 1 < pts.size(); ++i) {
    const double seg = std::hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]);
    if (walked + seg >= lookahead) {
      const double f = seg > 0 ? (lookahead - walked) / seg : 0.0;
      target = {pts[i][0] + (pts[i + 1][0] - pts[i][0]) * f, pts[i][1] + (pts[i + 1][1] - pts[i][1]) * f};
      found = true;
      break;
    }
    walked += seg;
  }
  if (!found) {  // the path ends before the lookahead: carry its last direction on
    const auto& a = pts[pts.size() - 2];
    const auto& b = pts.back();
    const double d = std::hypot(b[0] - a[0], b[1] - a[1]) == 0.0 ? 1.0 : std::hypot(b[0] - a[0], b[1] - a[1]);
    const double extra = lookahead - walked;
    target = {b[0] + (b[0] - a[0]) / d * extra, b[1] + (b[1] - a[1]) / d * extra};
  }
  const double reach = std::hypot(target[0], target[1]) == 0.0 ? 1.0 : std::hypot(target[0], target[1]);
  const double angle = std::atan2(2.0 * car::kWheelbaseM * target[1] / reach, reach);
  return std::min(std::max(angle, -car::kMaxSteerRad), car::kMaxSteerRad);
}

LaneFit Crossing::path_lane() const {
  const double c = std::cos(th_), s = std::sin(th_);
  std::vector<std::array<double, 2>> pts;
  for (const auto& p : path_) pts.push_back({c * (p[0] - x_) + s * (p[1] - y_), -s * (p[0] - x_) + c * (p[1] - y_)});
  std::vector<std::array<double, 2>> dense;  // every 0.5 m along the path
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    const double ax = pts[i][0], ay = pts[i][1], bx = pts[i + 1][0], by = pts[i + 1][1];
    const int n = std::max(1, static_cast<int>(std::hypot(bx - ax, by - ay) / 0.5));
    for (int k = 0; k < n; ++k) dense.push_back({ax + (bx - ax) * k / n, ay + (by - ay) * k / n});
  }
  dense.push_back(pts.back());
  const auto within = [](const std::array<double, 2>& p) { return -1.0 <= p[0] && p[0] <= kPathAheadM; };
  std::vector<std::array<double, 2>> near;
  for (const auto& p : dense)
    if (within(p)) near.push_back(p);
  double reach = -1e9;
  for (const auto& p : near) reach = std::max(reach, p[0]);
  if (near.size() < 6 || reach < 8.0) {  // the path ends: carry its last direction on
    const auto& a = pts[pts.size() - 2];
    const auto& b = pts.back();
    const double d = std::hypot(b[0] - a[0], b[1] - a[1]) == 0.0 ? 1.0 : std::hypot(b[0] - a[0], b[1] - a[1]);
    for (int k = 1; k <= 30; ++k) near.push_back({b[0] + (b[0] - a[0]) / d * k, b[1] + (b[1] - a[1]) / d * k});
    std::vector<std::array<double, 2>> kept;
    for (const auto& p : near)
      if (within(p)) kept.push_back(p);
    near = kept;
  }
  if (near.size() < 3) return {0.0, 0.0, 0.0, path_half_};
  // least squares y = c0 + c1 x + c2 x^2 (normal equations, Gaussian elimination)
  double m[3][4] = {};
  for (const auto& p : near) {
    const double pw[5] = {1.0, p[0], p[0] * p[0], p[0] * p[0] * p[0], p[0] * p[0] * p[0] * p[0]};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) m[i][j] += pw[i + j];
      m[i][3] += pw[i] * p[1];
    }
  }
  for (int i = 0; i < 3; ++i) {
    int pivot = i;
    for (int r = i + 1; r < 3; ++r)
      if (std::abs(m[r][i]) > std::abs(m[pivot][i])) pivot = r;
    for (int j = 0; j < 4; ++j) std::swap(m[i][j], m[pivot][j]);
    for (int r = 0; r < 3; ++r) {
      if (r == i) continue;
      const double f = m[r][i] / m[i][i];
      for (int j = i; j < 4; ++j) m[r][j] -= f * m[i][j];
    }
  }
  return {m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2], path_half_};
}

std::vector<std::array<double, 2>> Crossing::path_ahead() const {
  if (path_.empty()) return {};
  const double c = std::cos(th_), s = std::sin(th_);
  std::vector<std::array<double, 2>> pts, dense;
  for (const auto& p : path_) pts.push_back({c * (p[0] - x_) + s * (p[1] - y_), -s * (p[0] - x_) + c * (p[1] - y_)});
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    const double dx = pts[i + 1][0] - pts[i][0], dy = pts[i + 1][1] - pts[i][1];
    const int n = std::max(1, static_cast<int>(std::hypot(dx, dy) / 0.5));
    for (int k = 0; k < n; ++k) dense.push_back({pts[i][0] + dx * k / n, pts[i][1] + dy * k / n});
  }
  dense.push_back(pts.back());
  const auto a = pts[pts.size() - 2], b = pts.back();
  double d = std::hypot(b[0] - a[0], b[1] - a[1]);
  if (d == 0.0) d = 1.0;
  for (int k = 1; k <= 70; ++k)
    dense.push_back({b[0] + (b[0] - a[0]) / d * 0.5 * k, b[1] + (b[1] - a[1]) / d * 0.5 * k});
  size_t first = 0;
  for (size_t i = 1; i < dense.size(); ++i)
    if (std::hypot(dense[i][0], dense[i][1]) < std::hypot(dense[first][0], dense[first][1])) first = i;
  return {dense.begin() + first, dense.begin() + std::min(dense.size(), first + 71)};
}

LaneFit Crossing::virtual_lane() const {
  if (!path_.empty()) return path_lane();
  const Held& l = line_.value();
  const double dx = l.px - x_, dy = l.py - y_;
  const double c = std::cos(th_), s = std::sin(th_);
  const double ahead = c * dx + s * dy, left = -s * dx + c * dy;
  const double slope = std::tan(l.th - th_);
  return {left - slope * ahead, slope, 0.0, l.half};
}

void Crossing::see_lane(const std::optional<LaneFit>& fit) {
  if (changing_) {
    see_change_lane(fit);
    return;
  }
  if (stage_ != Stage::kCrossing) return;
  if (odo_ - start_ > kCrossMaxM) {
    enter(Stage::kLost);
    return;
  }
  if (odo_ - start_ < handover_m_) {
    agree_ = 0;
    return;
  }
  if (!fit)
    return;  // no lane in this picture: not a disagreement (the tracker may find one only every few frames), the count
             // stays
  const LaneFit v = virtual_lane();
  const bool same = std::abs(centre_y(*fit, 10.0) - centre_y(v, 10.0)) < kHandoverSidewaysM &&
                    std::abs((*fit)[1] + 20.0 * (*fit)[2] - v[1]) < kHandoverHeading;
  agree_ = same ? agree_ + 1 : 0;
  if (agree_ >= kHandoverCount) {
    start_ = odo_;
    enter(Stage::kDone);
  }
}

std::optional<double> Crossing::curve_speed_cap() const {
  if (path_.empty()) return std::nullopt;
  const double c = std::cos(th_), s = std::sin(th_);
  std::vector<std::array<double, 2>> pts;
  for (const auto& p : path_) pts.push_back({c * (p[0] - x_) + s * (p[1] - y_), -s * (p[0] - x_) + c * (p[1] - y_)});
  size_t nearest = 0;
  for (size_t i = 1; i < pts.size(); ++i)
    if (std::hypot(pts[i][0], pts[i][1]) < std::hypot(pts[nearest][0], pts[nearest][1])) nearest = i;
  const size_t first = nearest > 2 * kTurnBaseM ? nearest - 2 * kTurnBaseM
                                                : 0;  // and behind: a car still finishing a turn must not speed up
  const size_t last = std::min(pts.size(), nearest + static_cast<size_t>(kTurnLookM + kTurnBaseM + 1));
  std::vector<double> headings;  // of the segments from there on
  for (size_t i = first; i + 1 < last; ++i)
    headings.push_back(std::atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]));
  double curvature = 0.0;
  for (size_t i = 0; i + kTurnBaseM < headings.size();
       ++i) {  // the heading change over kTurnBaseM metres of path, per metre
    const double turned = headings[i + kTurnBaseM] - headings[i];
    curvature = std::max(curvature, std::abs(std::atan2(std::sin(turned), std::cos(turned))) / kTurnBaseM);
  }
  if (curvature < 1e-3) return std::nullopt;
  return std::max(kTurnMinMps, std::sqrt(kTurnLateralMps2 / curvature));
}

std::optional<double> Crossing::speed_cap() {
  if (stage_ == Stage::kApproach) {
    if (rolling_go()) return std::nullopt;
    return approach_.speed_cap(odo_, emergency_ ? kEmergencyDecel : kStopDecel);
  }
  if (stage_ == Stage::kCrossing) return curve_speed_cap();
  if (stage_ == Stage::kWaiting || stage_ == Stage::kLost) return 0.0;
  return std::nullopt;
}

}  // namespace parallax
