// The driving state machine. No ROS.
//
// FAULT: no new result for 0.3 s, its image older than 0.5 s, or no speedometer -> brake; leaving takes 3 healthy
// results. Then by what is in the lane (see road_users.hpp):
//  - a person or cyclist inside the stopping distance FROM CRUISE SPEED -> brake and wait, never creep up to them;
//  - anything else inside the stopping distance at the speed the car has NOW -> brake;
//  - a vehicle seen to be moving is followed kFollowGapS behind;
//  - something that gentle braking can handle -> SLOW; standing, it drives on once there is room again;
//  - someone just beside the lane who has not crossed is passed at walking pace ('caution').
// Else cruise. All times are simulator seconds, all distances metres.
#pragma once

#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "parallax_car/road_users.hpp"

namespace parallax {

enum class Mode { kDrive, kSlow, kStopWait, kFault };
const char* to_string(Mode mode);

struct Decision {
  double speed;
  std::string reason;
  double gap;  // front bumper to the nearest object in the lane
};

class Planner : public RoadUsers {
 public:
  Planner(double fx, double fy, double cx, int img_h, double cruise_mps, double cam_height_m, double cy);

  // The detections of the image taken at `stamp`, received at `arrived`.
  void see(const std::vector<Obj>& objs, double stamp, double arrived);
  Decision decide(double now);
  Mode mode() const { return mode_; }

  // Bumper gap needed to react and stop from speed v.
  static double stop_gap(double v);
  // The speed from which gentle braking still stands short of `gap`.
  static double stop_speed(double gap);
  // Speed behind a moving vehicle `gap` ahead.
  static double follow_speed(double gap);

 private:
  struct Gap {
    double gap;
    std::string cls;
  };
  double slow_gap(double v) const;
  double accel_limit(double gap) const;
  std::optional<std::string> fault(double now);
  void watch_room(double now, double gap, double have);
  std::optional<Decision> wait_for_person(double now, const std::vector<Gap>& gaps, double gap);
  std::optional<Decision> hard_brake(double now, double gap, double have);
  Decision drive_or_slow(double now, const std::vector<Gap>& gaps, double gap, double have, double travelled);
  Decision out(double now, double speed, const std::string& reason, double gap, Mode mode);

  static constexpr double kNever = -std::numeric_limits<double>::infinity();
  std::optional<double> stamp_;  // of the newest perception
  double arrived_ = kNever;
  Mode mode_ = Mode::kFault;
  std::optional<double> last_tick_;
  bool ran_ = false;         // has been healthy once
  std::optional<int> good_;  // healthy results since the last fault
  double slow_at_ = kNever;
  std::optional<double> stood_, room_since_;
  double last_threat_ = kNever;
  bool waiting_ = false;  // stopped for a person who is still there
  bool hard_ = false;     // emergency braking for a vehicle
  double last_hard_ = kNever;
};

}  // namespace parallax
