// Who is on the road and where, from the detections of one image after another. No ROS.
// Planner (planner.hpp) builds on this: what is here is perception bookkeeping, what the car does about it is there.
//
// People and cyclists are watched across the whole camera view: one moving towards the lane that can get there before
// the car does counts as in the lane already. Once someone has been through the lane and left it, the car drives on.
// Someone just beside the lane who has not been through it is reported as `beside`, since they may step in.
// An object in the lane with no distance is never ignored: predict, else estimate from box height, else at the bumper.
#pragma once

#include <array>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "parallax_car/lane_geom.hpp"

namespace parallax {

using Box = std::array<double, 4>;  // x, y, w, h in px of the left image

struct Obj {
  std::string cls;
  Box box;
  double z;  // planar depth from the camera, m; NaN: no distance
};

// Why something counts as in our lane: the nearest one is reported.
struct LaneEntry {
  double gap_z;
  std::string cls;
  std::array<int, 4> box;
  std::optional<double> measured_z;
  std::string why;
};

bool is_bonnet(const Box& box);
// Both spellings: D-Robotics' label file says 'motorbike', other label sets 'motorcycle'.
inline bool two_wheeler(const std::string& cls) {
  return cls == "bicycle" || cls == "motorbike" || cls == "motorcycle";
}

class RoadUsers {
 public:
  RoadUsers(double fx, double fy, double cx, int img_h, double cruise_mps, double cam_height_m, double cy);

  // A speedometer reading (m/s) at time t.
  void odometry(double t, double speed);
  bool has_odometry() const { return !odo_.empty(); }
  // The lane being followed; nothing: the way ahead is straight.
  void set_lane(const std::optional<LaneFit>& lane) { lane_ = lane; }
  // Through a junction: the held path ahead (x forward, y left), used instead of the lane (a parabola is not a turn).
  // Empty: none.
  void set_path(const std::vector<std::array<double, 2>>& path) { path_ = path; }
  // Take in the detections of the image taken at `stamp`.
  void sense(const std::vector<Obj>& objs, double stamp);

  int crossing_count() const { return crossing_; }
  const std::optional<LaneEntry>& nearest() const { return nearest_; }
  double cx() const { return cx_; }
  double fx() const { return fx_; }
  double fy() const { return fy_; }
  double cy() const { return cy_; }

 protected:
  struct InLane {
    std::string cls;
    Box box;
    double z;
  };
  struct OdoSample {
    double t, gone, speed;
  };

  double travel(double since, double until) const;
  double intended_speed() const;
  double own_speed() const { return odo_.empty() ? speed_ : odo_.back().speed; }

  double cruise_;
  double speed_;              // last command
  std::vector<InLane> seen_;  // in the lane, distance resolved
  std::vector<bool> moving_;  // beside seen_: a vehicle seen to be moving
  std::vector<double>
      lead_speed_;  // beside seen_: that vehicle's speed over the ground (m/s, a low estimate), 0 if not moving
  std::vector<double> beside_;  // distances of people beside the lane who have not crossed
  std::vector<OdoSample> odo_;

 private:
  struct Sighting {
    double stamp, bearing, z;
  };
  struct SeenBox {
    double stamp;
    Box box;
  };
  struct SizeSample {
    double stamp, product;  // distance x box height
  };
  struct WorldSample {
    double stamp, gone, z, height;
  };
  struct Held {
    double distance;
    Box box;
  };
  struct LaneMemory {
    std::string cls;
    Box box;
    double z, stamp;
  };
  struct History {
    std::vector<Sighting> s;
    std::vector<SizeSample> size;
    std::vector<SeenBox> boxes, shape;
    std::optional<Held> held;
  };
  struct Track {
    std::string kind;
    History h, before;  // before: as it was ahead of this sighting
    Box box{};
    double seen = 0;
    bool was_in = false;
    double far = 0;
    bool only_covered = false;
    std::optional<LaneMemory> lane;
    std::optional<std::pair<double, double>> beside;  // distance, stamp
    std::vector<WorldSample> world;
    bool move = false;
    double move_speed = 0.0;  // the latest speed estimate, m/s
    std::optional<double> move_since;
  };
  struct Memory {
    std::string cls;
    Box box;
    double z, stamp;
  };
  struct Found {
    std::vector<InLane> seen;
    std::vector<bool> moving;
    std::vector<double> speeds;
    std::vector<double> beside;
    std::vector<Memory> measured;
    std::vector<LaneEntry> why;
    std::set<size_t> used;
    int crossing = 0;
    void add(InLane entry, bool is_moving, LaneEntry reason, double speed = 0.0) {
      seen.push_back(std::move(entry));
      moving.push_back(is_moving);
      speeds.push_back(is_moving ? speed : 0.0);
      why.push_back(std::move(reason));
    }
  };
  struct Motion {
    double x, vx;  // metres right of the path, m/s
  };

  double gone(double t) const;
  double lane_right(double z) const;
  double path_left(double x) const;  // how far left of the car's axis the held path is, x metres ahead
  std::pair<double, double> sides(const Box& box, double z) const;
  bool in_lane(const Box& box, double z) const;
  double edge_off_axis(const Box& box, double z) const;
  bool covered(size_t index, const std::vector<Obj>& all) const;
  size_t track_for(const Obj& o, double stamp, std::set<size_t>& used, bool is_covered);
  double filtered_distance(Track& track, double stamp) const;
  double closing_rate(const Track& track) const;
  bool update_moving(Track& track, const Box& box, double z, double stamp) const;
  std::optional<Motion> lateral_motion(const Track& track, double stamp) const;
  bool on_course(const Obj& o, double z, const Motion& motion) const;
  static bool cleared(Track& track, double x);
  Obj road_checked(Obj o) const;
  std::pair<double, bool> distance(const Obj& o, double stamp) const;  // (distance, cut off)
  static std::vector<Obj> merge_twins(const std::vector<Obj>& objs);
  void place(size_t index, const std::vector<Obj>& all, double stamp, Found& found);
  void carry_missed(double stamp, Found& found) const;

  double fx_, fy_, cx_;
  int img_h_;
  double cam_height_, cy_;
  std::vector<Memory> memory_;
  std::vector<Track> tracks_;
  std::optional<LaneFit> lane_;
  std::vector<std::array<double, 2>> path_;
  int crossing_ = 0;
  std::optional<LaneEntry> nearest_;
};

}  // namespace parallax
