// What the car does at a signalled junction, straight through. No ROS.
#pragma once

#include <deque>
#include <optional>

#include "parallax_car/junction_vision.hpp"
#include "parallax_car/lane_geom.hpp"

namespace parallax {

// The stop line as a place on the road, from sightings and the odometer.
// What the light has been doing, for any signal and any change: its colour state, since when, every change with its
// time, and how long its ambers last (learned from the ambers watched from start to end; 3 s until then). A reading of
// nothing is no change: the head is small and the detector drops it for a moment (the state stands for kHoldS, then it
// is not read).
class LightWatch {
 public:
  struct Change {
    double t;
    int from, to;
  };
  void see(int colour, int overhead, double t);
  double amber_s() const;
  int current(double t) const;              // the state, or 0 once nothing has been read for kHoldS
  double for_s(int state, double t) const;  // seconds the light has been `state` without a change, or 0
  double amber_left(
      double t) const;  // seconds of amber left when it is amber now (a guess from the learned length), else 0
  double unseen_s(double t) const { return t - seen_t_; }
  const std::vector<Change>& changes() const { return changes_; }

 private:
  int state_ = 0;
  std::optional<double> since_;
  double seen_t_ = -1e9;
  std::vector<Change> changes_;
  std::vector<double> ambers_;
};

class Approach {
 public:
  void see(const std::optional<double>& distance, double odometer_then, double t, bool signal_seen);
  // Metres the car may still move, or nothing while no line is known (the camera's, else the map's once the car is near
  // it).
  std::optional<double> remaining(double odometer) const;
  std::optional<double> speed_cap(double odometer, double decel = 2.0) const;  // decel: gentle braking by default
  // The line the car stops for: the camera's, else the map's once the car is near it.
  std::optional<double> known(double odometer) const;
  std::optional<double> line() const { return line_; }  // the confirmed line, metres on the odometer
  // The map's prediction of the line (metres on the odometer): stands in while the camera has confirmed none, so that
  // the car still stops when the paint is hidden (a car ahead covers it).
  void expect(double odometer) { expected_ = odometer; }
  bool has_expected() const { return expected_.has_value(); }
  std::optional<double> expected() const { return expected_; }
  void adopt_expected() {  // the car stands at the predicted line and the camera never confirmed one: that is the line
    if (!line_) line_ = expected_;
  }

 private:
  std::optional<std::pair<double, double>> last_;  // position on the odometer, time
  int count_ = 0;
  std::optional<double> line_;
  std::optional<double> expected_;
};

// The light as the planner believes it: a state only after several equal full readings.
class Signal {
 public:
  int see(int reading, double t, int overhead);
  int state() const { return state_; }

 private:
  int state_ = 0, last_ = 0, count_ = 0;
  double t_ = -1e9;
};

enum class Stage { kApproach, kWaiting, kCrossing, kDone, kLost };
const char* to_string(Stage stage);

// The stage changes only in these places:
//   approach -> waiting   standing at the stop line                     (move_by)
//   waiting  -> crossing  a red-to-green change, with the lane line held (see_signal)
//   crossing -> done      the camera's lane agrees with the held line    (see_lane)
//   crossing -> lost      too far driven without that                    (see_lane)
//   done     -> approach  farther on, ready for the next junction        (move_by)
class Crossing {
 public:
  Crossing() { reset(); }

  // Without odometry: speed and the commanded steering angle over dt seconds.
  void move(double speed, double steer, double dt);
  void move_by(double ds, double dth, double speed);
  void see_arm(const std::optional<ArmFit>& line);
  // The map's path through this junction in the car frame (guidance.hpp), while approaching and waiting; it replaces
  // the painted lane.
  bool has_map_path() const { return map_path_.has_value(); }
  void see_map_path(const std::vector<std::array<double, 2>>& points, double half);
  // told: the junction's own timetable (green?, seconds left), when the car is sent one. Green with time enough left,
  // the camera's green is taken without having watched it change; anything but green keeps the car standing. It never
  // starts the car by itself.
  struct Told {
    bool green;
    double left;
  };
  void see_signal(int colour, int overhead, double t, const std::optional<Told>& told = std::nullopt);
  void see_lane(const std::optional<LaneFit>& fit);
  // The held line as a lane fit in the car's present frame.
  LaneFit virtual_lane() const;
  // The held map path from the car on, in the car's present frame, every 0.5 m for 35 m (straight on past its end);
  // empty without one.
  std::vector<std::array<double, 2>> path_ahead() const;
  // Steering angle (rad, left positive) to follow the held map path: pure pursuit on the path itself; nothing without a
  // path.
  std::optional<double> path_steering(double speed) const;
  std::optional<double> speed_cap();
  // A lane change on the road (lane_change.hpp): the car follows `path` (car frame, from change_path) in place of the painted lane, as
  // through a junction, until the camera's lane agrees with it. Only while approaching a junction and no path is held.
  bool start_change(const std::vector<std::array<double, 2>>& path, double half);
  bool changing() const { return changing_; }
  bool take_change_done() {  // true once, after a lane change has ended
    const bool done = changed_;
    changed_ = false;
    return done;
  }
  double change_driven() const { return odo_ - change_start_; }
  int change_agree() const { return agree_; }
  // The speed the bend of the held path ahead allows, or nothing on a straight one or without a path.
  std::optional<double> curve_speed_cap() const;

  Stage stage() const { return stage_; }
  bool has_line() const { return line_.has_value(); }
  double odometer() const { return odo_; }
  void expect_line(double odometer);  // the map's predicted next line, odometer metres (kept while the last junction is
                                      // still being left)
  bool line_expected() const {
    return pending_line_.has_value() || (stage_ == Stage::kApproach && approach_.has_expected());
  }  // (in kDone the approach is still the last junction's)
  std::optional<double> last_line() const {
    return last_line_;
  }  // where the junction just behind had its line (odometer m)
  // True while the approach to the line is not to stop at: a green read for kGreenRollS, the map's path placed for the
  // way through. A light that changes before the line: stop if the car still can, else (too close) go on. Never without
  // the path.
  bool rolling_go();
  bool rolling() const { return rolling_; }
  bool emergency() const {
    return emergency_;
  }  // braking hard for a light that changed too late for a comfortable stop
  const LightWatch& watch() const { return watch_; }
  double speed() const { return speed_; }
  double clock() const { return t_; }
  Approach& approach() { return approach_; }
  const Approach& approach() const { return approach_; }

 private:
  struct Held {
    double px, py, th, half;  // in the dead-reckoning frame
  };
  void reset();
  void enter(Stage stage) {  // the only place the stage changes
    if (stage == Stage::kDone)
      last_line_ = approach_.line();  // the junction just crossed: the route's later places are measured from its line
    stage_ = stage;
  }

  double x_ = 0, y_ = 0, th_ = 0, odo_ = 0;
  Stage stage_ = Stage::kApproach;
  std::optional<double> last_line_, pending_line_;
  Approach approach_;
  std::deque<ArmFit> arm_;
  bool seen_red_ = false;
  int reds_ = 0;
  double red_t_ = -1e9;
  std::optional<Held> line_;
  std::optional<std::pair<std::vector<std::array<double, 2>>, double>>
      map_path_;                             // dead-reckoning frame, half lane width
  std::vector<std::array<double, 2>> path_;  // the path held through the junction, dead-reckoning frame
  double path_half_ = 0;
  LaneFit path_lane() const;
  void watch(int colour, int overhead, double t);  // since when the light has been green without a break
  void commit();  // the front is past the line: a rolling car goes in; any car 2 m past it clears the junction,
                  // whatever the light
  void start_crossing();
  void see_change_lane(const std::optional<LaneFit>& fit);
  void finish_change();
  double speed_ = 0, t_ = 0;
  bool rolling_ = false, emergency_ = false;
  LightWatch watch_;
  double start_ = 0;
  int agree_ = 0;
  bool changing_ = false, changed_ = false;  // a lane change on the road is under way / has just ended
  double change_start_ = 0;                  // the odometer when it began
  double handover_m_ = 30.0;  // driven this far into the crossing, the camera's lane may be taken over
};

}  // namespace parallax
