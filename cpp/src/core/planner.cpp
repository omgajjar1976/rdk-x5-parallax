#include "parallax_car/planner.hpp"

#include <algorithm>
#include <cmath>

#include "parallax_car/car.hpp"

namespace parallax {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kStaleS = 0.3;                                    // silence: no new result
constexpr double kMaxAgeS = 0.5;                                   // age of the image behind the current result
constexpr double kReactS = 0.5, kDecelMps2 = 3.5, kGapMinM = 3.0;  // measured 4.0 m/s^2 from 20 km/h in the sim
constexpr double kGentleMps2 = 2.0;                                // SLOW lowers the command at most this fast
// the command rises faster the more free road there is
constexpr double kAccelMin = 1.0, kAccelMax = 2.5, kAccelSpanM = 15.0;
constexpr double kStopAtM = 3.5;       // gentle braking aims to stand here
constexpr double kGentleDelayS = 0.8;  // allows for a car that lags its command
constexpr int kRecoverResults = 3;
constexpr double kRestartGrowM = 0.8, kRoomEnoughM = 5.0, kStandingV = 0.1, kClearHoldS = 1.0;
constexpr double kWaitRelease = 1.5;  // keep waiting until a person is out of the lane or 1.5 x farther
constexpr double kHardReleaseM = 0.5;
constexpr double kCrawlMps = 0.25, kRestartMps = 0.5;
constexpr double kFollowGapS = 2.0;     // behind a vehicle seen to be moving
constexpr double kFollowMarginM = 0.6;  // never planned closer than the emergency distance plus this
constexpr double kCautionMps = 1.5;     // passing speed beside someone who may step in

bool wait_for(const std::string& cls) { return cls == "person" || two_wheeler(cls); }

}  // namespace

const char* to_string(Mode mode) {
  switch (mode) {
    case Mode::kDrive:
      return "DRIVE";
    case Mode::kSlow:
      return "SLOW";
    case Mode::kStopWait:
      return "STOP_WAIT";
    case Mode::kFault:
      return "FAULT";
  }
  return "?";
}

Planner::Planner(double fx, double fy, double cx, int img_h, double cruise_mps, double cam_height_m, double cy)
    : RoadUsers(fx, fy, cx, img_h, cruise_mps, cam_height_m, cy) {}

void Planner::see(const std::vector<Obj>& objs, double stamp, double arrived) {
  if (good_) {  // recovering from a fault: count healthy results in a row
    if (arrived - stamp > kMaxAgeS) good_ = 0;
    else good_ = arrived - arrived_ <= kStaleS ? *good_ + 1 : 1;
  }
  sense(objs, stamp);
  stamp_ = stamp;
  arrived_ = arrived;
}

double Planner::stop_gap(double v) { return v * kReactS + v * v / (2 * kDecelMps2) + kGapMinM; }

double Planner::stop_speed(double gap) {
  if (gap == kInf) return kInf;
  const double room = std::max(gap - kStopAtM, 0.0);
  return kGentleMps2 * (-kGentleDelayS + std::sqrt(kGentleDelayS * kGentleDelayS + 2 * room / kGentleMps2));
}

double Planner::follow_speed(double gap) {
  const double room = std::max(gap - kGapMinM - kFollowMarginM, 0.0);
  const double clear = kDecelMps2 * (-kReactS + std::sqrt(kReactS * kReactS + 2 * room / kDecelMps2));
  return std::min(gap / kFollowGapS, clear);
}

// closer than this, speed v has to come down
double Planner::slow_gap(double v) const { return kStopAtM + v * kGentleDelayS + v * v / (2 * kGentleMps2); }

double Planner::accel_limit(double gap) const {
  const double free = std::min(std::max((gap - slow_gap(cruise_)) / kAccelSpanM, 0.0), 1.0);
  return kAccelMin + (kAccelMax - kAccelMin) * free;
}

// the decision, in order of priority: the first step with an answer wins
Decision Planner::decide(double now) {
  const double travelled = stamp_ ? std::max(travel(*stamp_, now), 0.0) : 0.0;  // since the image
  std::vector<Gap> gaps;
  double gap = kInf;
  for (const InLane& s : seen_) {
    const double g = std::max(s.z - car::kBumperM - travelled, 0.0);
    gaps.push_back({g, s.cls});
    gap = std::min(gap, g);
  }
  if (const auto why = fault(now)) return out(now, 0.0, *why, gap, Mode::kFault);
  const double have = own_speed();
  watch_room(now, gap, have);
  if (auto d = wait_for_person(now, gaps, gap)) return *d;
  if (auto d = hard_brake(now, gap, have)) return *d;
  return drive_or_slow(now, gaps, gap, have, travelled);
}

// why the car must not drive: something it depends on is missing or old, or only just back
std::optional<std::string> Planner::fault(double now) {
  std::optional<std::string> why;
  if (!stamp_ || now - arrived_ > kStaleS || now - *stamp_ > kMaxAgeS) why = "no perception";
  else if (!odo_.empty() && now - odo_.back().t > kStaleS) why = "no speed";
  if (why) {
    if (ran_) good_ = 0;
    return why;
  }
  if (good_ && *good_ < kRecoverResults) return "recovering";
  good_.reset();
  ran_ = true;
  return std::nullopt;
}

// standing in STOP_WAIT: remember where, and since when there has been more room
void Planner::watch_room(double now, double gap, double have) {
  if (mode_ == Mode::kStopWait && have < kStandingV) {
    if (!stood_) stood_ = gap;
    if (gap >= std::min(*stood_ + kRestartGrowM, kRoomEnoughM)) {
      if (!room_since_) room_since_ = now;
    } else {
      room_since_.reset();
    }
  } else if (mode_ != Mode::kStopWait) {
    stood_.reset();
    room_since_.reset();
  }
}

// people are judged as if the car were at cruise speed, so it stops well short instead of creeping up
std::optional<Decision> Planner::wait_for_person(double now, const std::vector<Gap>& gaps, double gap) {
  double person = kInf;
  for (const Gap& g : gaps)
    if (wait_for(g.cls)) person = std::min(person, g.gap);
  const double limit = stop_gap(std::max(cruise_, intended_speed()));
  if (person <= limit * (waiting_ ? kWaitRelease : 1.0)) {
    waiting_ = true;
    last_threat_ = now;
    return out(now, 0.0, "brake", gap, Mode::kStopWait);
  }
  waiting_ = false;
  if (now - last_threat_ < kClearHoldS) return out(now, 0.0, "brake hold", gap, Mode::kStopWait);
  return std::nullopt;
}

// hard backstop for anything else, only if needed at the speed the car has now; no ramp, no delay
std::optional<Decision> Planner::hard_brake(double now, double gap, double have) {
  if (gap <= stop_gap(have) + (hard_ ? kHardReleaseM : 0.0)) {
    hard_ = true;
    last_hard_ = now;
    return out(now, 0.0, "brake", gap, Mode::kStopWait);
  }
  hard_ = false;
  if (gap == kInf && now - last_hard_ < kClearHoldS) return out(now, 0.0, "brake hold", gap, Mode::kStopWait);
  return std::nullopt;
}

// move the command towards what is wanted, gently
Decision Planner::drive_or_slow(double now, const std::vector<Gap>& gaps, double gap, double have, double travelled) {
  double wanted = cruise_;
  const double delay =
      stamp_ ? std::max(now - *stamp_, 0.0) : 0.0;  // the lead has driven on since the image, as we have
  for (size_t i = 0; i < gaps.size() && i < moving_.size(); ++i) {
    const double g = gaps[i].gap;
    const double lead = i < lead_speed_.size() ? lead_speed_[i] : 0.0;
    wanted = std::min(wanted, moving_[i] ? std::max(stop_speed(g), follow_speed(g + lead * delay)) : stop_speed(g));
  }
  double near = kInf;
  for (double z : beside_) near = std::min(near, std::max(z - car::kBumperM - travelled, 0.0));
  const double cautious = std::max(stop_speed(near), kCautionMps);  // never standing for someone beside
  const bool caution = cautious < wanted;
  wanted = std::min(wanted, cautious);
  if (stood_ && (!room_since_ || now - *room_since_ < kClearHoldS))
    return out(now, 0.0, "brake hold", gap, Mode::kStopWait);
  if (wanted < (speed_ == 0 ? kRestartMps : kCrawlMps)) return out(now, 0.0, "brake", gap, Mode::kStopWait);
  const double dt = last_tick_ ? std::min(std::max(now - *last_tick_, 0.0), 0.2) : 1.0 / 15;
  const bool fresh = !last_tick_ || mode_ == Mode::kStopWait || mode_ == Mode::kFault;
  const double base = fresh ? std::max(have, 0.0) : speed_;  // after a stop the ramp starts at the real speed
  if (wanted < cruise_ - 1e-9) slow_at_ = now;
  const Mode mode = now - slow_at_ < kClearHoldS ? Mode::kSlow : Mode::kDrive;
  if (mode == Mode::kSlow && wanted >= cruise_ - 1e-9) wanted = std::min(base, cruise_);
  const double speed = wanted > base ? std::min(wanted, base + accel_limit(std::min(gap, near)) * dt)
                                     : std::max(wanted, base - kGentleMps2 * dt);
  stood_.reset();
  room_since_.reset();
  return out(now, speed, mode == Mode::kDrive ? "cruise" : (caution ? "caution" : "follow"), gap, mode);
}

Decision Planner::out(double now, double speed, const std::string& reason, double gap, Mode mode) {
  speed_ = speed;
  mode_ = mode;
  last_tick_ = now;
  return {speed, reason, gap};
}

}  // namespace parallax
