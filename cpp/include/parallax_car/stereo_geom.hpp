// Image and stereo helpers of the perception node. No ROS, no BPU.
#pragma once

#include <cstdint>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

namespace parallax {

struct Disparity {
  std::optional<double> median;  // px, nothing with fewer than 5 matching patches
  std::optional<double> iqr;
  int patches = 0;
};

// Median disparity over textured patches in the middle of box (x0, y0, x1, y1). L, R: rectified grey images.
Disparity box_disparity(const cv::Mat& left, const cv::Mat& right, const double box[4], int max_disp);
// Disparity search range (px) that reaches min_distance_m; the full range if that is 0 or fx*B is unknown.
int search_px(double fx_b, double min_distance_m, int full = 260);

// A detection in model-input or image pixels.
struct RawBox {
  float x0, y0, x1, y1;
  int cls;
  float score;
};

constexpr int kTrafficLight = 9;  // COCO class id
// Keep this detection? Traffic lights have their own, lower threshold: their lamp must still be read as a clearly lit
// colour, and a head of 7 x 18 px against a dark wall scored only 0.15-0.24.
inline bool wanted(const RawBox& box, float score, float light_score) {
  return box.score >= (box.cls == kTrafficLight ? light_score : score);
}

// Second look at the upper part of the picture, at 2x: three overlapping tiles, half the image wide, in the model's
// shape (input height / width = 0.6). Small, far traffic lights are only a few pixels in the whole picture.
constexpr int kTileCount = 3, kTileZoom = 2;
struct TileRect {
  int x, y, w, h;
};
TileRect tile_rect(int k, int width, int height);  // tile k (mod 3) in image pixels
// Boxes found in the 2x enlarged tile -> image pixels.
void tile_boxes_back(std::vector<RawBox>& boxes, const TileRect& rect);

// One YOLO head level: cls (cells x classes) logits and box (cells x 64) DFL bins, both float, row major.
void decode_level(const float* cls, const float* box, int cells, int grid_width, int classes, int stride, float score,
                  std::vector<RawBox>& out);
// Class-wise non-maximum suppression, best first.
std::vector<RawBox> nms(const std::vector<RawBox>& boxes, double iou_threshold);
// Letterboxed model-input pixels -> image pixels, clipped to the image.
void scale_boxes_back(std::vector<RawBox>& boxes, int image_w, int image_h, int input_w, int input_h);

// Letterbox an NV12 frame (y: HxW, uv: H/2 x W/2 two-channel) into out (input_h * 3/2 x input_w, 8 bit).
void letterbox_nv12(const cv::Mat& y, const cv::Mat& uv, int input_h, int input_w, cv::Mat& out);
// Two BGR frames -> one NV12 frame, left above right (the camera driver's layout).
std::vector<uint8_t> bgr_pair_to_nv12(const cv::Mat& left, const cv::Mat& right);

// StereoNet's depth (uint16 mm) as a second opinion on a box (x, y, w, h).
double net_distance(const cv::Mat& depth_mm, const int box[4]);
// Under gate_m the nearer of our distance and the network's. Never makes an object farther or invents one.
double nearer_check(double z, const cv::Mat& depth_mm, const int box[4], double gate_m);

}  // namespace parallax
