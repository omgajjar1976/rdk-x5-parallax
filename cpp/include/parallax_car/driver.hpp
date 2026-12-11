// The driver: everything the car knows, and the one command it gives. No ROS; the planner node feeds it.
// One rule for speed: the planner proposes, the junction and the LiDAR may only lower it, and whoever sets the lowest
// value gives the reason. All times are simulator seconds.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "parallax_car/guidance.hpp"
#include "parallax_car/junction.hpp"
#include "parallax_car/lidar_geom.hpp"
#include "parallax_car/planner.hpp"
#include "parallax_car/signal_map.hpp"

namespace parallax {

struct Settings {
  double cruise_mps = 20 / 3.6;
  double cam_height_m = 0.0;  // camera above a flat road; 0 = road distance off
  bool steer = false;         // follow the lane; false: straight road, steering 0
  bool stop_line = false;     // handle a signalled junction (needs steer)
  bool use_lidar = true;
  bool use_odom = true;
  double net_check_m = 0.0;  // StereoNet second opinion under this distance; 0 = off
  // the map (config/maps/<world>_map.json) and the route on it: "lane,offset" to "road,offset"; "none" = no map:
  // junctions are crossed on the painted straight lane
  std::string map_file = "none", route_from = "none", route_to = "none";
  std::string signal_heads = "none";  // the map's heads of the approach: "ahead,left,height;..." (signal_map.hpp)
  bool lane_change = false;  // change lanes on a road to be in the lane a turn needs (needs the side LiDAR, lane_change.hpp)
};

struct Command {
  double speed = 0, steer = 0;
  std::string reason;
};

struct Detection {
  std::string cls;
  std::array<int, 4> box;      // x, y, w, h
  double z;                    // NaN: no distance
  std::optional<double> lamp;  // colour code of a traffic light
};

// The perception node's lane message.
struct LaneMessage {
  double stamp = 0;
  std::optional<LaneFit> fit;
  std::optional<double> stop;
  std::optional<ArmFit> arm;
};

class Driver {
 public:
  explicit Driver(const Settings& settings);

  // The camera's calibration; true the first time (the planner starts).
  bool camera(double fx, double fy, double cx, double cy, int height);
  void stereonet_depth(int64_t key, const cv::Mat& depth_mm);
  void lidar_scan(const std::vector<Point>& points, double stamp, double now);
  void side_scan(const std::vector<Point>& points, double now);  // the blind-spot LiDAR: is the next lane free?
  void odometry(double x, double y, double heading, double speed, double now);
  void speedometer(double speed, double now);
  void lane_seen(const LaneMessage& lane, double now);
  // The junctions' timetable as received (signal_timing.hpp); before the car has set off, the route is planned again
  // with it.
  void signal_plan(const std::string& text, double now);
  void traffic(const std::string& text, double now);      // slow roads: JSON {road: m/s}; a change asks for a new route
  void destination(const std::string& text, double now);  // a new destination: "road,metres along it"
  // key: the image's stamp in nanoseconds; stamp: the same in seconds.
  void detections(int64_t key, double stamp, const std::vector<Detection>& found, double now);

  bool has_camera() const { return planner_ != nullptr; }
  bool ready() const { return planner_ && planner_->has_odometry(); }
  std::pair<Command, nlohmann::json> step(double now);
  // The straight line being followed through a junction, or null.
  nlohmann::json held_line() const;
  nlohmann::json head_rois() const;  // where the map puts our heads in the picture, [[u, v, w, h], ...], or null
  std::string indicator() const;     // 'left', 'right' or 'off': the turn the route takes next

  const Settings& settings() const { return set_; }
  std::optional<Stage> junction_stage() const;

 private:
  struct Odom {
    double x, y, heading;
  };
  std::vector<Obj> checked_objects(int64_t key, const std::vector<Detection>& found);
  void read_light(const std::vector<Detection>& found, double stamp);
  // While waiting at the line: the route's next junction path, placed on the lane the car measures.
  void place_map_path(const std::optional<LaneFit>& fit, double now);
  // The colour the map's heads show, or nothing without a map entry, a confirmed line or a lane.
  void expect_line();
  std::optional<LaneMemory::Pose> pose(double now) const;
  void verify_lane(const LaneFit& fit, double now);
  // The camera's lane while it is fresh and not distrusted, else the remembered one ("map hold"), else nothing.
  std::optional<LaneFit> lane_in_use(double now, std::optional<double> stamp = std::nullopt) const;
  void see_pose(const LaneFit& fit, double now);
  std::optional<double> goal_cap() const;
  std::optional<int> map_reading(const std::vector<Head>& heads) const;
  // what the timetable says of the route's next junction movement
  std::optional<SignalTiming::State> told(double t) const;
  void replan_now(double now);  // plan again when something asked for it, where a new route can still be followed
  std::optional<double> glide(
      double now) const;              // the speed that arrives just after the timetable's green, while it says red
  nlohmann::json map_status() const;  // where the car believes it is, the roads still to drive, the destination
  // the route as junction movements, from the map; with a timetable and the time of setting off it counts the signals
  void make_guide(const SignalTiming* timing, std::optional<double> t0);
  void steer(double now, double& speed, std::string& reason, double& angle, const std::optional<double>& cap) const;
  void limit(double now, double& speed, std::string& reason, const std::optional<double>& cap) const;
  nlohmann::json status(double now, const Command& command, double gap, const std::optional<double>& cap);
  bool crossing() const { return junction_ && junction_->stage() == Stage::kCrossing; }
  // following a held path: through a junction, or across to the next lane
  bool held() const { return crossing() || (junction_ && junction_->changing()); }
  void maybe_change_lane(double now);  // the route moves to the next lane on this road: start when there is room and the lane is free
  void lane_change_done(double now);

  Settings set_;
  std::unique_ptr<Planner> planner_;
  std::unique_ptr<Crossing> junction_;
  std::unique_ptr<Guard> lidar_;
  Signal signal_;
  std::vector<MapHead> map_heads_;
  std::unique_ptr<RouteMap> map_;
  std::optional<Guide> guide_;
  std::optional<SignalTiming> timing_;
  std::string plan_text_, traffic_text_;
  std::map<std::string, double> speeds_;  // what traffic is making on slow roads
  std::pair<std::string, double> goal_;   // the destination
  std::string replan_for_, route_note_;   // why a new route is wanted; what the last attempt came to
  LaneMemory
      memory_;  // the lane carried on by odometry: the second opinion on the camera, and the lane when it sees none
  int differing_ = 0;                           // camera lanes in a row that disagree with the memory
  mutable std::string lane_source_ = "camera";  // where the lane in use comes from
  LanePose pose_;  // where the car stands in its lane on the approach, for placing the map's path
  double speed_ = 0, angle_ = 0;
  std::array<int, 2> side_clear_{0, 0};  // scans in a row that show the next lane free: [left, right]
  double side_t_ = -1e9;                 // when the side LiDAR was last heard
  bool changes_ok_ = true;               // false once a lane change on this road could not be done: the route keeps the lane
  std::string change_note_;
  nlohmann::json change_debug_;
  std::optional<StampedLane> lane_;
  std::optional<Odom> odom_;
  double odom_t_ = -1e9;
  std::optional<double> speed_t_;
  std::optional<std::vector<Head>> lamps_;
  double light_t_ = -1e9;
  std::optional<double> stop_seen_;
  std::deque<std::pair<int64_t, cv::Mat>> depths_;
  std::array<int, 3> net_seen_{0, 0, 0};
  std::optional<std::array<double, 3>> arrived_;
  nlohmann::json log_det_;
};

}  // namespace parallax
