#include "parallax_car/road_users.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>

#include "parallax_car/car.hpp"
#include "parallax_car/numeric.hpp"

namespace parallax {
namespace {

constexpr double kLaneSeenM = 25.0;          // the lane is fitted this far; beyond it the bend is not extrapolated
constexpr double kHalfLaneM = 1.4;           // corridor half width around the camera axis
constexpr Box kBonnet = {92, 287, 478, 65};  // own bonnet as the camera sees it (simulator)
constexpr double kPredictS = 0.3;
// second distance for vehicles, from where the box meets a flat road (needs the camera's height and a level camera)
constexpr double kFootHiddenPx = 3, kHorizonMinPx = 3, kRoadMinRatio = 0.5;
constexpr double kTwinIou = 0.6;     // two vehicle boxes overlapping this much are one vehicle reported twice
constexpr double kPersonMaxM = 2.0;  // bounds how far a person with a given box height can be
constexpr double kLostHoldS = 0.5;   // a lane object missing from a result or two is still there
// a vehicle with something nearer over its box: used for this result, but not remembered
constexpr double kCoverShare = 0.15, kCoverLower = 0.15;
// distance far out is noisy, so one reading never decides
constexpr double kDistWindowS = 1.0, kDistQuantile = 0.25, kNearNowGapM = 5.0, kStandingMps = 0.3;
constexpr double kSameBoxShift = 0.25, kSameBoxScale = 0.15, kSameBoxWidth = 0.2;
constexpr double kSizeWindowS = 3.0, kSizeTol = 1.15;
constexpr size_t kSizeRank = 2;
constexpr size_t kSizeHeights = 5;
constexpr double kSizeJump = 1.10;   // a sudden tall box cannot pull an object closer
constexpr double kShapeJump = 1.20;  // one vehicle keeps its shape
// is it moving: position from box height, a low percentile of the slopes
constexpr double kMoveWindowS = 2.0, kMoveMinSpanS = 1.5;
constexpr size_t kMoveMinSightings = 8;
constexpr double kMovePctl = 15, kMoveOnMps = 1.5, kMoveOffMps = 1.0, kMoveConfirmS = 0.5, kMoveMinBoxPx = 22;
constexpr double kCautionSideM = 3.0;
constexpr double kWindowS = 0.8, kMinSpanS = 0.29;
constexpr size_t kMinSightings = 4;
constexpr double kReturnM = 1.0, kMinLateralMps = 0.5, kHorizonS = 3.0, kHorizonExtraS = 1.0;

constexpr double kImpliedMinM = 0.10;  // see road_users.py
constexpr double kAboveRoadSlope =
    0.1;  // a box ending this far above the horizon (rows per fy) hangs in the air: no road user
double min_height(const std::string& cls) {
  if (two_wheeler(cls)) return 1.0;
  static const std::map<std::string, double> heights = {{"person", 1.0}, {"car", 1.2}, {"truck", 2.0}, {"bus", 2.5}};
  const auto it = heights.find(cls);
  return it == heights.end() ? 0.0 : it->second;
}
bool road_user(const std::string& cls) { return min_height(cls) > 0; }
bool vehicle(const std::string& cls) { return cls == "car" || cls == "truck" || cls == "bus"; }
bool tracked(const std::string& cls) { return cls == "person" || cls == "bicycle"; }
// a track continues only with its own kind: the detector swaps these among themselves, never a person for a car
std::string kind_of(const std::string& cls) {
  if (vehicle(cls)) return "vehicle";
  if (two_wheeler(cls)) return "two-wheeler";
  return cls;
}
bool measured(double z) { return std::isfinite(z) && z > 0; }

double overlap(const Box& a, const Box& b) {
  const double w = std::max(0.0, std::min(a[0] + a[2], b[0] + b[2]) - std::max(a[0], b[0]));
  return w * std::max(0.0, std::min(a[1] + a[3], b[1] + b[3]) - std::max(a[1], b[1]));
}

std::array<int, 4> to_int(const Box& b) {
  return {static_cast<int>(b[0]), static_cast<int>(b[1]), static_cast<int>(b[2]), static_cast<int>(b[3])};
}

bool same_box(const Box& box, const Box& was) {
  const double shift = std::abs((box[0] + box[2] / 2) - (was[0] + was[2] / 2));
  return shift <= std::max(kSameBoxShift * was[2], 4.0) &&
         std::abs(box[3] / std::max(was[3], 1.0) - 1) <= kSameBoxScale &&
         std::abs(box[2] - was[2]) <= std::max(kSameBoxWidth * was[2], 3.0);
}

template <typename T>
void keep_recent(std::vector<T>& items, double stamp, double window) {
  items.erase(std::remove_if(items.begin(), items.end(), [&](const T& s) { return !(stamp - s.stamp <= window); }),
              items.end());
}

}  // namespace

bool is_bonnet(const Box& box) {
  return box[1] >= kBonnet[1] - 10 && overlap(box, kBonnet) > 0.5 * kBonnet[2] * kBonnet[3];
}

RoadUsers::RoadUsers(double fx, double fy, double cx, int img_h, double cruise_mps, double cam_height_m, double cy)
    : cruise_(cruise_mps),
      speed_(cruise_mps),
      fx_(fx),
      fy_(fy),
      cx_(cx),
      img_h_(img_h),
      cam_height_(cam_height_m),
      cy_(cy) {}

void RoadUsers::odometry(double t, double speed) {
  if (!odo_.empty() && t <= odo_.back().t) return;
  const double so_far = odo_.empty() ? 0.0 : odo_.back().gone + (speed + odo_.back().speed) / 2 * (t - odo_.back().t);
  odo_.erase(std::remove_if(odo_.begin(), odo_.end(), [&](const OdoSample& s) { return !(t - s.t <= 3.0); }),
             odo_.end());
  odo_.push_back({t, so_far, speed});
}

double RoadUsers::gone(double t) const {
  for (size_t i = 0; i + 1 < odo_.size(); ++i) {
    const OdoSample &a = odo_[i], &b = odo_[i + 1];
    if (a.t <= t && t <= b.t) return a.gone + (b.gone - a.gone) * (t - a.t) / (b.t - a.t);
  }
  const OdoSample& s = t < odo_.front().t ? odo_.front() : odo_.back();
  return s.gone + s.speed * (t - s.t);
}

double RoadUsers::travel(double since, double until) const {
  return odo_.empty() ? speed_ * (until - since) : gone(until) - gone(since);
}

// Where the path first reaches x; past the furthest it reaches (a turn of 90 degrees goes no further forward) as at
// that point.
double RoadUsers::path_left(double x) const {
  if (x <= path_.front()[0]) return path_.front()[1];
  double far_x = path_.front()[0], far_y = path_.front()[1];
  for (size_t i = 0; i + 1 < path_.size(); ++i) {
    const double ax = path_[i][0], ay = path_[i][1], bx = path_[i + 1][0], by = path_[i + 1][1];
    if (ax <= x && x <= bx && bx > ax) return ay + (by - ay) * (x - ax) / (bx - ax);
    if (bx > far_x) far_x = bx, far_y = by;
  }
  return far_y;
}

double RoadUsers::lane_right(double z) const {
  if (!path_.empty()) return car::kCamLeftM - path_left(std::max(z + car::kCamForwardM, 0.0));
  if (!lane_) return 0.0;
  const double x = std::min(std::max(z + car::kCamForwardM, 0.0), kLaneSeenM);
  return car::kCamLeftM - ((*lane_)[0] + (*lane_)[1] * x + (*lane_)[2] * x * x);
}

// metres right of our path of the box's two sides
std::pair<double, double> RoadUsers::sides(const Box& box, double z) const {
  const double shift = lane_right(z);
  return {(box[0] - cx_) * z / fx_ - shift, (box[0] + box[2] - cx_) * z / fx_ - shift};
}

bool RoadUsers::in_lane(const Box& box, double z) const {
  const auto [left, right] = sides(box, z);
  return left < kHalfLaneM && right > -kHalfLaneM;
}

double RoadUsers::edge_off_axis(const Box& box, double z) const {
  const auto [left, right] = sides(box, z);
  return std::max({left, -right, 0.0});
}

bool RoadUsers::covered(size_t index, const std::vector<Obj>& all) const {
  const auto [x, y, w, h] = all[index].box;
  (void)x;
  for (size_t i = 0; i < all.size(); ++i) {
    const Box& b = all[i].box;
    if (i != index && !is_bonnet(b) && overlap(all[index].box, b) > kCoverShare * w * h &&
        b[1] + b[3] > y + h + std::max(kCoverLower * h, 4.0))
      return true;
  }
  return false;
}

// the track this sighting continues (or a new one): same kind, matched by position and size in the image
size_t RoadUsers::track_for(const Obj& o, double stamp, std::set<size_t>& used, bool is_covered) {
  const std::string kind = kind_of(o.cls);
  const double bearing = (o.box[0] + o.box[2] / 2 - cx_) / fx_;
  std::optional<std::pair<double, size_t>> best;
  for (size_t k = 0; k < tracks_.size(); ++k) {
    const Box& box = tracks_[k].box;
    const double dt = stamp - tracks_[k].seen;
    if (used.count(k) || tracks_[k].kind != kind || !(0 < dt && dt <= 0.5)) continue;
    const double du = std::abs((o.box[0] + o.box[2] / 2) - (box[0] + box[2] / 2));
    const double dv = std::abs((o.box[1] + o.box[3] / 2) - (box[1] + box[3] / 2));
    const double ratio = o.box[3] / std::max(box[3], 1.0);
    if (du <= std::max({o.box[2], box[2], 12.0}) + 120 * dt && dv <= std::max({o.box[3], box[3], 12.0}) &&
        0.6 <= ratio && ratio <= 1.67) {
      if (!best || du + dv < best->first) best = {du + dv, k};
    }
  }
  if (!best) {
    Track fresh;
    fresh.kind = kind;
    fresh.box = o.box;
    tracks_.push_back(std::move(fresh));
    best = {0.0, tracks_.size() - 1};
  }
  used.insert(best->second);
  Track& track = tracks_[best->second];
  if (track.only_covered && !is_covered) track.h = History{};  // first clear sight: nothing so far was its own
  track.only_covered = is_covered && (track.h.s.empty() || track.only_covered);
  track.before = track.h;
  track.seen = stamp;
  History& h = track.h;
  keep_recent(h.s, stamp, kDistWindowS);
  h.s.push_back({stamp, bearing, o.z});
  track.box = o.box;
  keep_recent(h.boxes, stamp, kDistWindowS);
  h.boxes.push_back({stamp, o.box});
  keep_recent(h.size, stamp, kSizeWindowS);
  h.size.push_back({stamp, o.z * std::max(o.box[3], 1.0)});
  keep_recent(h.shape, stamp, kSizeWindowS);
  h.shape.push_back({stamp, o.box});
  return best->second;
}

// one distance for a tracked object from its recent readings
double RoadUsers::filtered_distance(Track& track, double stamp) const {
  History& h = track.h;
  const double newest = h.s.back().z;
  const double rate = closing_rate(track);
  std::vector<double> zs;
  for (const Sighting& s : h.s) zs.push_back(s.z - rate * (stamp - s.stamp));  // every reading carried to now
  std::sort(zs.begin(), zs.end());
  double est = zs[static_cast<size_t>(kDistQuantile * static_cast<double>(zs.size() - 1))];
  if (h.size.size() >= 5) {  // an object that looks no smaller has not got much farther
    std::vector<double> sizes;
    for (const SizeSample& s : h.size) sizes.push_back(s.product);
    std::sort(sizes.begin(), sizes.end());
    std::vector<double> recent;
    for (size_t i = h.boxes.size() > kSizeHeights ? h.boxes.size() - kSizeHeights : 0; i < h.boxes.size(); ++i)
      recent.push_back(h.boxes[i].box[3]);
    std::sort(recent.begin(), recent.end());
    double height =
        std::min(track.box[3], kSizeJump * (recent[recent.size() / 2] + recent[(recent.size() - 1) / 2]) / 2);
    const double x = track.box[0], w = track.box[2];
    if (track.kind == "vehicle" && x > 2 && x + w < 2 * cx_ - 2) {  // whole width in the picture
      std::vector<double> shapes;
      for (const SeenBox& b : h.shape) shapes.push_back(b.box[3] / std::max(b.box[2], 1.0));
      std::sort(shapes.begin(), shapes.end());
      if (shapes.size() >= 8) height = std::min(height, kShapeJump * shapes[shapes.size() / 2] * w);
    }
    est = std::min(est, kSizeTol * sizes[kSizeRank] / std::max(height, 1.0));
  }
  if (newest - car::kBumperM <= kNearNowGapM) est = std::min(est, newest);
  if (own_speed() >= kStandingMps) {
    h.held.reset();
    return est;
  }
  const Box box = track.box;
  if (h.held && !same_box(box, h.held->box)) h.held.reset();  // it moved: the held distance no longer applies
  if (h.held) {
    est = std::min(est, h.held->distance);  // nothing moved, so nothing got farther
    h.held->distance = est;
  } else if (std::all_of(h.boxes.begin(), h.boxes.end(), [&](const SeenBox& b) { return same_box(box, b.box); })) {
    h.held = Held{est, box};
  }
  return est;
}

// how fast the gap is closing: between 0 (drives as fast as we do) and our speed (stands)
double RoadUsers::closing_rate(const Track& track) const {
  const double own = own_speed();
  std::vector<double> slopes;
  const auto& s = track.h.s;
  for (size_t i = 0; i < s.size(); ++i)
    for (size_t j = i + 1; j < s.size(); ++j)
      if (s[j].stamp - s[i].stamp >= 0.25) slopes.push_back((s[i].z - s[j].z) / (s[j].stamp - s[i].stamp));
  if (slopes.size() < 4) return std::max(own, 0.0);
  std::sort(slopes.begin(), slopes.end());
  return std::min(std::max(median_sorted(slopes), 0.0), std::max(own, 0.0));
}

// true once this vehicle has been seen to move for a while; false again as soon as it may be standing
bool RoadUsers::update_moving(Track& track, const Box& box, double z, double stamp) const {
  const auto [x, y, w, h] = box;
  const bool whole = h >= kMoveMinBoxPx && x > 2 && x + w < 2 * cx_ - 2 && y + h < img_h_ - 2;
  if (whole) {
    keep_recent(track.world, stamp, kMoveWindowS);
    track.world.push_back({stamp, odo_.empty() ? 0.0 : gone(stamp), z, std::max(h, 1.0)});
  }
  const auto& hist = track.world;
  std::optional<double> speed;
  if (whole && hist.size() >= kMoveMinSightings && stamp - hist.front().stamp >= kMoveMinSpanS) {
    std::vector<double> sizes;
    for (const WorldSample& s : hist) sizes.push_back(s.z * s.height);
    std::sort(sizes.begin(), sizes.end());
    const double k = sizes[sizes.size() / 2];  // distance x box height of this object
    std::vector<double> slopes;
    for (size_t i = 0; i < hist.size(); ++i) {
      for (size_t j = i + 1; j < hist.size(); ++j) {
        const double dt = hist[j].stamp - hist[i].stamp;
        if (dt >= 0.5)
          slopes.push_back(((hist[j].gone + k / hist[j].height) - (hist[i].gone + k / hist[i].height)) / dt);
      }
    }
    std::sort(slopes.begin(), slopes.end());
    if (slopes.size() >= kMoveMinSightings)
      speed = slopes[static_cast<size_t>(static_cast<double>(slopes.size()) * kMovePctl / 100)];
    if (speed) track.move_speed = std::max(*speed, 0.0);
  }
  if (track.move) {  // once confirmed it stays until it may be standing again
    if (!speed || *speed < kMoveOffMps) {
      track.move = false;
      track.move_since.reset();
    }
  } else if (speed && *speed > kMoveOnMps) {
    if (!track.move_since) track.move_since = stamp;
    track.move = stamp - *track.move_since >= kMoveConfirmS;
  } else {
    track.move_since.reset();
  }
  return track.move;
}

// metres right of the path and m/s for a tracked person; nothing until reliable. Position from the image column, times
// one distance for the whole window corrected for our own travel, so distance jitter cannot fake sideways motion.
std::optional<RoadUsers::Motion> RoadUsers::lateral_motion(const Track& track, double stamp) const {
  std::vector<Sighting> tr;
  for (const Sighting& s : track.h.s)
    if (stamp - s.stamp <= kWindowS) tr.push_back(s);
  if (tr.size() < kMinSightings || stamp - tr.front().stamp < kMinSpanS) return std::nullopt;
  std::vector<double> zs;
  for (const Sighting& s : tr) zs.push_back(s.z - travel(s.stamp, stamp));
  std::sort(zs.begin(), zs.end());
  const double now_z = median_sorted(zs);
  std::vector<double> ts, xs;
  for (const Sighting& s : tr) {
    const double d = now_z + travel(s.stamp, stamp);
    ts.push_back(s.stamp - stamp);
    xs.push_back(s.bearing * d - lane_right(d));
  }
  double mt = 0, mx = 0;
  for (size_t i = 0; i < ts.size(); ++i) {
    mt += ts[i];
    mx += xs[i];
  }
  mt /= static_cast<double>(ts.size());
  mx /= static_cast<double>(xs.size());
  double num = 0, den = 0;
  for (size_t i = 0; i < ts.size(); ++i) {
    num += (ts[i] - mt) * (xs[i] - mx);
    den += (ts[i] - mt) * (ts[i] - mt);
  }
  const double vx = num / den;
  return Motion{mx - vx * mt, vx};
}

// outside the lane now, but moving towards it fast enough to be in it when the car gets there
bool RoadUsers::on_course(const Obj& o, double z, const Motion& m) const {
  if (m.x * m.vx >= 0 || std::abs(m.vx) < kMinLateralMps) return false;
  const double half_width = o.box[2] * z / fx_ / 2;
  const double to_go = std::max(std::abs(m.x) - half_width - kHalfLaneM, 0.0);
  const double horizon =
      std::min(std::max(z - car::kBumperM, 0.0) / std::max(intended_speed(), 1.0) + kHorizonExtraS, kHorizonS);
  return to_go <= std::abs(m.vx) * horizon;
}

// true while someone who has been through the lane has not come back from the farthest point since
bool RoadUsers::cleared(Track& track, double x) {
  if (!track.was_in) return false;
  track.far = std::max(track.far, std::abs(x));
  if (track.far - std::abs(x) >= kReturnM) {
    track.was_in = false;
    track.far = 0.0;
  }
  return track.was_in;
}

// the nearer of stereo and road-contact distance (stereo reading long is the dangerous side)
Obj RoadUsers::road_checked(Obj o) const {
  const double foot = o.box[1] + o.box[3];
  if (cam_height_ == 0.0 || !vehicle(o.cls) || !measured(o.z) ||
      foot >= std::min(kBonnet[1], static_cast<double>(img_h_)) - kFootHiddenPx || foot - cy_ < kHorizonMinPx)
    return o;
  const double road = fy_ * cam_height_ / (foot - cy_);
  if (kRoadMinRatio * o.z <= road && road < o.z) o.z = road;
  return o;
}

std::pair<double, bool> RoadUsers::distance(const Obj& o, double stamp) const {
  if (measured(o.z)) return {o.z, false};
  for (const Memory& m : memory_) {  // 1: seen with a distance just now
    const double inter = overlap(o.box, m.box);
    const double united = o.box[2] * o.box[3] + m.box[2] * m.box[3] - inter;
    if (m.cls == o.cls && stamp - m.stamp <= kPredictS && inter > 0.3 * united)
      return {m.z - travel(m.stamp, stamp), false};
  }
  const double z = fy_ * min_height(o.cls) / std::max(o.box[3], 1.0);  // 2: box height, smallest plausible object
  return {z, o.box[1] + o.box[3] >= img_h_ - 2};                       // 3: cut off by the edge: height useless
}

// the detector can report one vehicle twice (car and truck): keep one, with the nearer distance
std::vector<Obj> RoadUsers::merge_twins(const std::vector<Obj>& objs) {
  std::vector<Obj> kept;
  for (const Obj& o : objs) {
    bool twin = false;
    for (Obj& other : kept) {
      const double both = overlap(o.box, other.box);
      const double either = o.box[2] * o.box[3] + other.box[2] * other.box[3] - both;
      if (vehicle(o.cls) && vehicle(other.cls) && both > kTwinIou * either) {
        if (measured(o.z) && !(std::isfinite(other.z) && 0 < other.z && other.z <= o.z)) other = o;
        twin = true;
        break;
      }
    }
    if (!twin) kept.push_back(o);
  }
  return kept;
}

double RoadUsers::intended_speed() const {
  return std::max(speed_ > 0 ? speed_ : cruise_, odo_.empty() ? 0.0 : odo_.back().speed);
}

void RoadUsers::sense(const std::vector<Obj>& objs, double stamp) {
  Found found;
  tracks_.erase(
      std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track& t) { return !(stamp - t.seen <= 0.5); }),
      tracks_.end());
  std::vector<Obj> believable = objs;
  // without its distance when that cannot be: a few pixels read as near would be a thing a few cm big (a stereo
  // mismatch)
  for (Obj& o : believable)
    if (measured(o.z) && std::max(o.box[2], o.box[3]) * o.z / fy_ < kImpliedMinM)
      o.z = std::numeric_limits<double>::quiet_NaN();
  const std::vector<Obj> merged = merge_twins(believable);
  for (size_t i = 0; i < merged.size(); ++i)
    if (road_user(merged[i].cls) && !is_bonnet(merged[i].box) &&
        merged[i].box[1] + merged[i].box[3] >= cy_ - kAboveRoadSlope * fy_)
      place(i, merged, stamp, found);
  carry_missed(stamp, found);
  beside_ = found.beside;
  crossing_ = found.crossing;
  nearest_.reset();
  if (!found.why.empty()) {
    nearest_ = *std::min_element(found.why.begin(), found.why.end(), [](const LaneEntry& a, const LaneEntry& b) {
      return std::tie(a.gap_z, a.cls, a.box) < std::tie(b.gap_z, b.cls, b.box);
    });
  }
  memory_.erase(
      std::remove_if(memory_.begin(), memory_.end(), [&](const Memory& m) { return !(stamp - m.stamp <= kPredictS); }),
      memory_.end());
  memory_.insert(memory_.end(), found.measured.begin(), found.measured.end());
  seen_ = std::move(found.seen);
  moving_ = std::move(found.moving);
  lead_speed_ = std::move(found.speeds);
}

// one road user: how far, and whether it is in our lane, about to be, beside it, or none of our business
void RoadUsers::place(size_t index, const std::vector<Obj>& all, double stamp, Found& found) {
  Obj o = all[index];
  const bool is_covered = vehicle(o.cls) && covered(index, all);
  o = road_checked(o);
  auto [z, cut_off] = distance(o, stamp);
  const bool has_z = measured(o.z);
  if (has_z && o.cls == "person") {  // a reading that jumps long cannot beat the box height
    o.z = std::min(o.z, fy_ * kPersonMaxM / std::max(o.box[3], 1.0));
    z = std::min(z, o.z);
  }
  Track* track = nullptr;
  std::optional<Motion> motion;
  if (has_z) {
    if (!is_covered) found.measured.push_back({o.cls, o.box, o.z, stamp});
    track = &tracks_[track_for(o, stamp, found.used, is_covered)];
    z = filtered_distance(*track, stamp);
    if (is_covered) z = std::min(z, o.z);
    if (tracked(o.cls)) motion = lateral_motion(*track, stamp);
  }
  // where it is needs this box with a distance of the same moment: the cautious filtered distance lags
  double here = z;
  if (track) {
    track->lane.reset();
    track->beside.reset();
    std::vector<double> recent;
    const auto& s = track->h.s;
    for (size_t i = s.size() > 3 ? s.size() - 3 : 0; i < s.size(); ++i) recent.push_back(s[i].z);
    std::sort(recent.begin(), recent.end());
    here = std::max(z, recent[recent.size() / 2]);
    if (is_covered && !track->only_covered) track->h = track->before;  // used for this result only
  }
  const bool goes = track && !is_covered && vehicle(o.cls) && update_moving(*track, o.box, o.z, stamp);
  const std::array<int, 4> box = to_int(o.box);
  const std::optional<double> shown = has_z ? std::optional<double>(round_to(o.z, 2)) : std::nullopt;
  if (in_lane(o.box, here)) {
    const double at = cut_off ? car::kBumperM : z;  // no usable distance -> as if at the bumper
    found.add({o.cls, o.box, at}, goes, {at, o.cls, box, shown, "in lane"}, track ? track->move_speed : 0.0);
    if (track) {
      track->lane = LaneMemory{o.cls, o.box, z, stamp};
      track->was_in = true;
      track->far = 0.0;
    }
  } else if (motion && !cleared(*track, motion->x) && on_course(o, here, *motion)) {
    ++found.crossing;
    found.add({o.cls, o.box, z}, false, {z, o.cls, box, shown, "on course"});
    track->lane = LaneMemory{o.cls, o.box, z, stamp};
  } else if (track && tracked(o.cls) && edge_off_axis(o.box, here) < kCautionSideM) {
    const double x = motion ? motion->x : (o.box[0] + o.box[2] / 2 - cx_) / fx_ * here - lane_right(here);
    if (!cleared(*track, x)) {
      found.beside.push_back(z);
      track->beside = {z, stamp};
    }
  }
}

// in the lane (or waiting beside it) a moment ago and not in this result: still there
void RoadUsers::carry_missed(double stamp, Found& found) const {
  for (size_t k = 0; k < tracks_.size(); ++k) {
    const Track& track = tracks_[k];
    if (found.used.count(k)) continue;
    if (track.lane && stamp - track.lane->stamp <= kLostHoldS) {
      const double z = track.lane->z - travel(track.lane->stamp, stamp);
      found.add({track.lane->cls, track.lane->box, z}, false,
                {z, track.lane->cls, to_int(track.lane->box), std::nullopt, "missed, carried"});
    }
    if (track.beside && stamp - track.beside->second <= kLostHoldS)
      found.beside.push_back(track.beside->first - travel(track.beside->second, stamp));
  }
}

}  // namespace parallax
