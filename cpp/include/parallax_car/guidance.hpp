// Turn-by-turn from the map: which junction movement comes next on the route, and its path through the junction in the
// car's own frame (x forward from the rear axle, y left). No ROS. The same as src/guidance.py.
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "parallax_car/lane_geom.hpp"
#include "parallax_car/route_map.hpp"

namespace parallax {

// One junction movement of the route (pointers into the RouteMap, which must outlive it).
struct GuideStep {
  const MapLane* lane;
  const MapLink* link;
  const MapLane* to_lane;
  std::string dir;
  bool signalled;
};

// Where the car stands in its lane for placing the map's path: the median of the camera's lane fits (offset c0, heading
// c1) from the approach to the line, taken between kPoseWindowM before it. Nearer fits are spoiled by the paint across
// the lane and the bonnet.
class LanePose {
 public:
  static constexpr double kPoseNearM = 5.0, kPoseFarM = 30.0;
  // to_line_m: from the rear axle to the line; pose: the rear axle's in the odometry frame when the camera measured, if
  // known.
  void see(double to_line_m, const LaneFit& fit, const std::optional<LaneMemory::Pose>& pose = std::nullopt);
  void clear() {
    fits_.clear();
    last_.reset();
  }
  // latest: the newest fit, used while none has been taken in the window; pose: the rear axle's now. Each sample is
  // first carried to the present pose: it is a line on the road, not on the car.
  LaneFit fit(const LaneFit& latest, const std::optional<LaneMemory::Pose>& pose = std::nullopt) const;

 private:
  static constexpr size_t kKept = 80;
  static constexpr double kEveryM = 0.5;  // one sample per this much driving: a car standing in the window adds none
  struct Sample {
    double c0, c1;
    std::optional<LaneMemory::Pose> pose;
  };
  std::vector<Sample> fits_;
  std::optional<double> last_;  // to_line_m of the last sample
};

class Guide {
 public:
  // start_offset: metres from the start of the first lane to the car's rear axle. goal_offset: metres from the start of
  // the destination road to where the rear axle is to stop. base: the odometer when the car was at start_offset (a
  // route planned on the way).
  explicit Guide(const Route& route, double start_offset = 0.0, double goal_offset = 0.0, double base = 0.0);
  const Route& route() const { return route_; }
  // The lane the route moves to on the road the car is on (`lane`), or null when the route keeps that lane.
  const MapLane* change_needed(const MapLane& lane) const;
  // The same route from `target` on, once the car has changed lanes: `offset` metres along it, at odometer `odometer`.
  Guide after_change(const MapLane& target, double offset, double odometer) const;
  std::pair<std::string, double> goal() const { return {route_.lanes.back()->road, goal_offset_}; }
  double base() const { return base_; }
  const GuideStep* current() const { return index_ < steps_.size() ? &steps_[index_] : nullptr; }
  // Where the map puts the stop line of the next junction, metres on the odometer, or nothing (no signalled junction
  // ahead, or no line behind to measure from). odometer: the car's rear axle now. last_line: the line of the junction
  // just behind, same odometer.
  std::optional<double> expected_line(double odometer, const std::optional<double>& last_line) const;
  // Where the destination is, metres on the odometer (the rear axle there), or nothing before the last junction
  // movement is made or when there is no line behind to measure from. last_line: as for expected_line.
  std::optional<double> goal_position(const std::optional<double>& last_line) const;
  const GuideStep* previous() const { return index_ > 0 ? &steps_[index_ - 1] : nullptr; }  // the movement just made
  double start_offset() const { return start_offset_; }
  void advance() { ++index_; }             // the junction just crossed is done
  size_t index() const { return index_; }  // junction movements made
  bool arrived() const { return index_ >= steps_.size(); }

  // From the car along its own lane to the lane's end, through the junction and on along the next lane, in the car
  // frame, and the half lane width after the junction. line_x: the stop line ahead of the rear axle (m); fit: the lane
  // the car stands in. The car's lane fit with the curvature taken from the map's lane shape (the camera's curvature is
  // noise on a straight lane).
  static LaneFit map_fit(const GuideStep& step, double line_x, const LaneFit& fit);
  // Metres the car drives from this lane's stop point to the start of the lane after the junction (as if on its centre
  // line): the way it drives, so an arc through a tight turn counts as the arc, not as the longer path the map draws.
  static double transit_m(const GuideStep& step);
  // The way through a junction the car can drive, or nothing to keep the map's own path: a full turn drawn tighter than
  // kTurnRadiusM on average is replaced by an arc of that radius tangent to both lanes. In the map's frame, from the
  // stop point onto the lane after, and the index of the arc's last point.
  static std::optional<std::pair<std::vector<Point2>, size_t>> turn_path(const GuideStep& step, const Point2& stop,
                                                                         double yaw_map);
  static std::pair<std::vector<Point2>, double> path(const GuideStep& step, double line_x, const LaneFit& fit);

 private:
  Route route_;
  double base_ = 0.0;
  std::vector<GuideStep> steps_;
  size_t index_ = 0;
  double start_offset_ = 0.0, goal_offset_ = 0.0;
};

}  // namespace parallax
