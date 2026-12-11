// What finds objects in one NV12 left image. The board's detector runs on the BPU (bpu_detector.cpp).
#pragma once

#include <memory>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "parallax_car/stereo_geom.hpp"

namespace parallax {

class Detector {
 public:
  virtual ~Detector() = default;
  // y: HxW 8 bit; uv: H/2 x W/2, two channels. Boxes in image pixels, best first.
  virtual std::vector<RawBox> detect(const cv::Mat& y, const cv::Mat& uv) = 0;
  virtual std::string name() const = 0;
};

// What marks the lane lines in one NV12 left image.
class LaneSegmenter {
 public:
  virtual ~LaneSegmenter() = default;
  // y: HxW 8 bit; uv: H/2 x W/2, two channels. -> HxW mask, 255 on lane lines.
  virtual cv::Mat lines(const cv::Mat& y, const cv::Mat& uv) = 0;
  virtual std::string name() const = 0;
};

// The lane-line model on the BPU; throws if this build has no BPU library or the model cannot be loaded.
std::unique_ptr<LaneSegmenter> make_bpu_lane_segmenter(const std::string& model_path);

// The BPU detector; throws if this build has no BPU library or the model cannot be loaded.
std::unique_ptr<Detector> make_bpu_detector(const std::string& model_path, float score, float light_score,
                                            double nms_iou);

}  // namespace parallax
