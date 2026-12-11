// The perception pipeline for one stacked stereo frame: lane work, detection, a distance per box. No ROS.
#pragma once

#include <deque>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "parallax_car/detector.hpp"
#include "parallax_car/driver.hpp"

namespace parallax {

const char* coco_name(int class_id);

// An NV12 frame (y: HxW; uv: H/2 x W/2, two channels) shrunk to height x width: one (height * 3/2) x width buffer.
cv::Mat nv12_resized(const cv::Mat& y, const cv::Mat& uv, int height, int width);
// The lane model's two score planes (not a line, a line) -> a mask of size `full`, 255 on lines. Strides in floats.
cv::Mat lines_mask(const float* background, const float* line, int height, int width, int row_stride, int pixel_stride,
                   cv::Size full);

struct Target {
  std::string name, label;  // label: "<class> <Z>m" for the web view
  std::array<int, 4> box;
  float confidence;
  std::vector<std::pair<std::string, double>> attributes;
};

// lane_cam_height_m 0 = no lane work. forward/left: the left camera from the rear axle.
struct PerceptionSettings {
  double min_distance_m = 0.0;
  double lane_cam_height_m = 0.0;
  double lane_cam_forward_m = 1.72;
  double lane_cam_left_m = 0.04;
  double lane_width_m = kLaneWidthM;  // from the map
  bool closer_look = true;            // a 2x second look at the picture while waiting at a line
  bool blob_lamps = true;             // lit lamps found by their own look, whatever the detector says
  double nms_iou = 0.45;              // for joining the first and the second look
};

class Perception {
 public:
  // segmenter: the lane-line network; without one the lane comes from the paint finder alone.
  Perception(const PerceptionSettings& settings, std::unique_ptr<Detector> detector,
             std::unique_ptr<LaneSegmenter> segmenter = nullptr);
  ~Perception();

  void camera(double fx, double fy, double cx, double cy, double tx_px_mm);
  bool ready() const { return fx_b_.has_value(); }
  double horizon() const { return horizon_; }  // the picture row of the camera's own height
  double fx_b() const { return fx_b_.value_or(0.0); }
  void ego_speed(double speed) { ego_speed_ = speed; }
  void held_line(const std::optional<LaneFit>& held) { held_ = held; }
  // Where the planner's map says our signal heads are in the picture ([u, v, w, h] each), read directly in the next
  // pictures.
  void head_rois(std::vector<std::array<double, 4>> rois) { head_rois_ = std::move(rois); }
  bool lane_enabled() const { return tracker_ != nullptr; }
  std::string detector_name() const { return detector_->name(); }

  // The lane to steer by, paint across it and, at a junction, the straight lane ahead. uv: the frame's colour plane,
  // for the network.
  LaneMessage find_lane(const cv::Mat& left, double stamp, const cv::Mat& uv = {});
  const cv::Mat& lane_mask() const { return lane_mask_; }  // of the last frame; empty without a network
  bool lane_from_network() const { return tracker_ && tracker_->from_network(); }
  // While waiting at a line one tile per frame is looked at in 2x too; its traffic lights join those of the last tiles.
  std::vector<RawBox> detect(const cv::Mat& y, const cv::Mat& uv);
  void look_closer(bool on) { look_closer_ = on; }  // for tests; find_lane sets it
  std::vector<Target> targets(const cv::Mat& left, const cv::Mat& right, const cv::Mat& uv,
                              const std::vector<RawBox>& boxes) const;

 private:
  PerceptionSettings set_;
  std::unique_ptr<Detector> detector_;
  std::unique_ptr<LaneSegmenter> segmenter_;
  cv::Mat lane_mask_;
  std::unique_ptr<LaneTracker> tracker_;
  std::unique_ptr<StopLine> stop_line_;
  std::unique_ptr<ArmLine> arm_line_;
  std::optional<double> fx_b_, ego_speed_;
  double horizon_ = 0.0;
  std::optional<LaneFit> held_;
  std::vector<std::array<double, 4>> head_rois_;
  double stop_seen_t_ = -1e9;
  int frame_n_ = 0;
  bool look_closer_ = false;
  mutable bool direct_ok_ = false;  // the map's heads were all read directly in the last frame: no zoomed second look
  int tile_n_ = 0;
  std::deque<std::vector<RawBox>> tiles_;  // traffic lights of the last tiles, in image pixels
};

}  // namespace parallax
