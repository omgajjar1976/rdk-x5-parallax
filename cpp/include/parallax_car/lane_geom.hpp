// Lane from painted lines in the left camera image, and the steering that follows it. No ROS.
// Car frame: x forward from the rear axle, y left, metres. Flat road, level camera.
// Lane model: centre y(x) = c0 + c1 x + c2 x^2, its two lines at y(x) +/- half.
#pragma once

#include <array>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

namespace parallax {

using LaneFit = std::array<double, 4>;  // c0, c1, c2, half

inline constexpr double kLaneWidthM = 5.38;  // between line centres, unless the map says otherwise (the city's)

struct StampedLane {
  LaneFit fit;
  double stamp;  // of the image it was found in
};

double centre_y(const LaneFit& fit, double x);
// Steering angle (rad, left positive) towards the lane centre a short way ahead.
double pure_pursuit(const LaneFit& fit, double speed_mps);
// From the last good lane; nothing when it is missing or too old (the caller must stop).
std::optional<double> steering(const std::optional<LaneFit>& fit, double fit_age_s, double speed_mps);
// The fit to judge an image's detections with (it may be newer than the detections).
std::optional<LaneFit> lane_for(const std::optional<StampedLane>& lane, double image_stamp);

// The lane carried on by odometry: where the lane the camera last measured lies NOW, from how the car has moved since.
// The second opinion on the camera's lane, and the lane when the camera sees none. Pose: the rear axle's (x, y,
// heading) in the odometry frame.
class LaneMemory {
 public:
  struct Pose {
    double x, y, heading;
  };
  static constexpr double kHoldM = 40.0,
                          kHoldS = 12.0;     // good for this much driving and time after the last trusted lane
  static constexpr double kDistrustM = 2.5;  // a camera lane this far (at 10 m ahead) from the memory's is not ours
  void clear() { anchor_.reset(); }
  void anchor_at(const LaneFit& fit, const Pose& pose, double t) { anchor_ = Anchor{fit, pose, t}; }
  std::optional<LaneFit> predict(const Pose& pose, double t) const;
  // How far the camera's lane is from the remembered one, sideways at 10 m ahead (left positive).
  static double differs(const LaneFit& camera, const LaneFit& remembered);

 private:
  struct Anchor {
    LaneFit fit;
    Pose pose;
    double t;
  };
  std::optional<Anchor> anchor_;
};

class LaneTracker {
 public:
  LaneTracker(double fx, double fy, double cx, double cy, double cam_height_m, double cam_forward_m, double cam_left_m,
              double lane_width_m = kLaneWidthM);
  // The fit from this frame, or nothing when the lines cannot be seen well enough.
  // With a segmentation network's lane-line mask (image-sized, non-zero = line) the fit comes from that; the paint
  // finder takes the frame only when the mask gives no lane.
  std::optional<LaneFit> update(const cv::Mat& grey, const cv::Mat& mask = {});
  bool from_network() const { return from_network_; }  // where the last frame's points came from
  // Start the next search from this fit (the line held while crossing a junction).
  // Only a hint: the misses go on counting, and after a few of them the search ignores it (the held line is where
  // odometry thinks the lane is, up to 1.5 m off after a turn).
  void set_prior(const LaneFit& fit) { fit_ = fit; }

 private:
  struct Mark {
    double x, y;
  };
  std::vector<Mark> marks(const cv::Mat& grey) const;
  std::vector<Mark> mask_marks(const cv::Mat& mask) const;
  std::vector<Mark> runs(const cv::Mat& top, int above, double widest_m) const;
  std::optional<LaneFit> fit_points(const std::vector<Mark>& points);

  double half_;  // half the expected lane width
  std::vector<double> xs_, ys_;
  cv::Mat map_u_, map_v_, kernel_;
  std::optional<LaneFit> fit_;
  int misses_ = 0;  // frames in a row without a lane
  bool from_network_ = false;
};

}  // namespace parallax
