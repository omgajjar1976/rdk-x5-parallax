#include "parallax_car/perception.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <opencv2/imgproc.hpp>

#include "parallax_car/zoom.hpp"

namespace parallax {
namespace {
constexpr double kAtRestMps = 0.3;      // below this the car counts as standing
constexpr double kStopRecentS = 120.0;  // the straight lane ahead is looked for this long after a stop line...
constexpr int kArmEvery = 4;            // ...and only every 4th frame
constexpr double kStraightC2 = 0.01;    // the approach lane may be carried straight on if it bends less than this (1/m:
                                        // radius over 100 m, at most 1.1 m off over 15 m)

// class names as in D-Robotics' coco_classes.names
constexpr const char* kCoco[80] = {
    "person",         "bicycle",    "car",           "motorbike",     "aeroplane",   "bus",           "train",
    "truck",          "boat",       "traffic light", "fire hydrant",  "stop sign",   "parking meter", "bench",
    "bird",           "cat",        "dog",           "horse",         "sheep",       "cow",           "elephant",
    "bear",           "zebra",      "giraffe",       "backpack",      "umbrella",    "handbag",       "tie",
    "suitcase",       "frisbee",    "skis",          "snowboard",     "sports ball", "kite",          "baseball bat",
    "baseball glove", "skateboard", "surfboard",     "tennis racket", "bottle",      "wine glass",    "cup",
    "fork",           "knife",      "spoon",         "bowl",          "banana",      "apple",         "sandwich",
    "orange",         "broccoli",   "carrot",        "hot dog",       "pizza",       "donut",         "cake",
    "chair",          "sofa",       "pottedplant",   "bed",           "diningtable", "toilet",        "tvmonitor",
    "laptop",         "mouse",      "remote",        "keyboard",      "cell phone",  "microwave",     "oven",
    "toaster",        "sink",       "refrigerator",  "book",          "clock",       "vase",          "scissors",
    "teddy bear",     "hair drier", "toothbrush"};
}  // namespace

const char* coco_name(int class_id) { return class_id >= 0 && class_id < 80 ? kCoco[class_id] : "?"; }

Perception::Perception(const PerceptionSettings& settings, std::unique_ptr<Detector> detector,
                       std::unique_ptr<LaneSegmenter> segmenter)
    : set_(settings), detector_(std::move(detector)), segmenter_(std::move(segmenter)) {}

Perception::~Perception() = default;

void Perception::camera(double fx, double fy, double cx, double cy, double tx_px_mm) {
  if (set_.lane_cam_height_m > 0 && !tracker_ && fx > 0) {
    tracker_ = std::make_unique<LaneTracker>(fx, fy, cx, cy, set_.lane_cam_height_m, set_.lane_cam_forward_m,
                                             set_.lane_cam_left_m, set_.lane_width_m);
    stop_line_ = std::make_unique<StopLine>(fx, fy, cx, cy);
    arm_line_ = std::make_unique<ArmLine>(fx, fy, cx, cy);
  }
  if (fx > 0 && tx_px_mm < 0) fx_b_ = -tx_px_mm / 1000.0;  // P[3] = -fx*B with B in mm
  if (fx > 0) horizon_ = cy;
}

cv::Mat nv12_resized(const cv::Mat& y, const cv::Mat& uv, int height, int width) {
  cv::Mat out(height * 3 / 2, width, CV_8U);
  cv::resize(y, out.rowRange(0, height), cv::Size(width, height), 0, 0, cv::INTER_AREA);
  cv::Mat colour(height / 2, width / 2, CV_8UC2, out.ptr(height), out.step);
  cv::resize(uv, colour, colour.size(), 0, 0, cv::INTER_AREA);
  return out;
}

cv::Mat lines_mask(const float* background, const float* line, int height, int width, int row_stride, int pixel_stride,
                   cv::Size full) {
  cv::Mat small(height, width, CV_8U), out;
  for (int r = 0; r < height; ++r) {
    uint8_t* row = small.ptr<uint8_t>(r);
    for (int c = 0; c < width; ++c) {
      const size_t at = static_cast<size_t>(r) * row_stride + static_cast<size_t>(c) * pixel_stride;
      row[c] = line[at] > background[at] ? 255 : 0;
    }
  }
  cv::resize(small, out, full, 0, 0, cv::INTER_NEAREST);
  return out;
}

LaneMessage Perception::find_lane(const cv::Mat& left, double stamp, const cv::Mat& uv) {
  LaneMessage out;
  out.stamp = stamp;
  if (!tracker_) return out;
  if (held_) tracker_->set_prior(*held_);  // crossing a junction: search from the line the planner is holding
  lane_mask_ = segmenter_ && !uv.empty() ? segmenter_->lines(left, uv) : cv::Mat();
  out.fit = tracker_->update(left, lane_mask_);
  out.stop = stop_line_->find(left, out.fit);  // paint across our lane: where a junction starts
  if (out.stop) stop_seen_t_ = stamp;
  ++frame_n_;
  // only where it can matter (at rest, a stop line seen before) and only every 4th frame: it is the costly step
  const bool at_rest = ego_speed_ && std::abs(*ego_speed_) < kAtRestMps;
  const bool near_line = at_rest && 0.0 <= stamp - stop_seen_t_ && stamp - stop_seen_t_ < kStopRecentS;
  look_closer_ = set_.closer_look && near_line;
  if (near_line && frame_n_ % kArmEvery == 0) {
    out.arm = arm_line_->find(left);
    // no paint inside the junction: go on in the lane the car stands in, if it is not bending
    if (!out.arm && out.fit && std::abs((*out.fit)[2]) < kStraightC2)
      out.arm = ArmFit{(*out.fit)[0], (*out.fit)[1], (*out.fit)[3]};
  }
  return out;
}

namespace {
// overlap (intersection over union) above `threshold`, as in the Python overlaps()
bool overlaps_any(const RawBox& b, const std::vector<RawBox>& others, double threshold) {
  return std::any_of(others.begin(), others.end(), [&](const RawBox& o) {
    const double w = std::min<double>(b.x1, o.x1) - std::max<double>(b.x0, o.x0);
    const double h = std::min<double>(b.y1, o.y1) - std::max<double>(b.y0, o.y0);
    const double both = std::max(w, 0.0) * std::max(h, 0.0);
    const double either = (static_cast<double>(b.x1) - b.x0) * (static_cast<double>(b.y1) - b.y0) +
                          (static_cast<double>(o.x1) - o.x0) * (static_cast<double>(o.y1) - o.y0) - both;
    return both > threshold * either;
  });
}
}  // namespace

std::vector<RawBox> Perception::detect(const cv::Mat& y, const cv::Mat& uv) {
  std::vector<RawBox> boxes = detector_->detect(y, uv);
  if (!look_closer_ ||
      direct_ok_) {  // (a second YOLO pass costs about 40 ms: not when the map-guided read has the lamps)
    tiles_.clear();
    return boxes;
  }
  const TileRect rect = tile_rect(tile_n_++, y.cols, y.rows);
  const cv::Mat big_y = zoom2x(y(cv::Rect(rect.x, rect.y, rect.w, rect.h)));
  const cv::Mat big_uv = zoom2x(uv(cv::Rect(rect.x / 2, rect.y / 2, rect.w / 2, rect.h / 2)));
  std::vector<RawBox> found = detector_->detect(big_y, big_uv);
  found.erase(std::remove_if(found.begin(), found.end(), [](const RawBox& b) { return b.cls != kTrafficLight; }),
              found.end());
  tile_boxes_back(found, rect);
  tiles_.push_back(std::move(found));
  if (tiles_.size() > static_cast<size_t>(kTileCount)) tiles_.pop_front();
  // the second look only ADDS lights: one the first look found keeps its own box (its lamp colour is read from it)
  std::vector<RawBox> first;
  std::copy_if(boxes.begin(), boxes.end(), std::back_inserter(first),
               [](const RawBox& b) { return b.cls == kTrafficLight; });
  for (const auto& tile : tiles_)
    for (const RawBox& b : tile)
      if (!overlaps_any(b, first, 0.3)) boxes.push_back(b);
  return nms(boxes, set_.nms_iou);
}

std::vector<Target> Perception::targets(const cv::Mat& left, const cv::Mat& right, const cv::Mat& uv,
                                        const std::vector<RawBox>& boxes) const {
  std::vector<Target> out;
  cv::Mat bgr;  // colour is needed only to read traffic lights
  const int search = search_px(fx_b(), set_.min_distance_m);
  for (const RawBox& b : boxes) {
    const double box[4] = {b.x0, b.y0, b.x1, b.y1};
    const Disparity d = box_disparity(left, right, box, search);
    const double z = d.median && *d.median > 0.5 ? fx_b() / *d.median : NAN;
    Target t;
    t.name = coco_name(b.cls);
    char label[96];
    if (std::isfinite(z)) std::snprintf(label, sizeof label, "%s %.2fm", t.name.c_str(), z);
    else std::snprintf(label, sizeof label, "%s ?m", t.name.c_str());
    t.label = label;
    t.box = {static_cast<int>(b.x0), static_cast<int>(b.y0), static_cast<int>(b.x1 - b.x0),
             static_cast<int>(b.y1 - b.y0)};
    t.confidence = b.score;
    if (t.name == "traffic light") {
      if (bgr.empty()) cv::cvtColorTwoPlane(left, uv, bgr, cv::COLOR_YUV2BGR_NV12);
      const float xyxy[4] = {b.x0, b.y0, b.x1, b.y1};
      t.attributes.emplace_back("lamp", head_colour(bgr, xyxy));
    }
    t.attributes.emplace_back("distance_m", z);
    t.attributes.emplace_back("disparity_px", d.median.value_or(0.0));
    t.attributes.emplace_back("disparity_iqr_px", d.iqr.value_or(0.0));
    t.attributes.emplace_back("patches", d.patches);
    out.push_back(std::move(t));
  }
  direct_ok_ = !head_rois_.empty() && horizon_ > 0;  // cleared below by a head that cannot be read
  if (!head_rois_.empty() &&
      horizon_ >
          0) {  // where the map says our heads are: read there directly, in place of the detector's lights near it
    const int top = static_cast<int>(horizon_) / 2 * 2;
    cv::Mat upper;
    cv::cvtColorTwoPlane(left.rowRange(0, top), uv.rowRange(0, top / 2), upper, cv::COLOR_YUV2BGR_NV12);
    for (const auto& r : head_rois_) {
      const int colour = read_region(upper, r[0], r[1], r[2], r[3]);
      if (!colour) {
        direct_ok_ = false;
        continue;
      }
      const double reach = 2.0 * std::max(r[2], r[3]);
      out.erase(std::remove_if(out.begin(), out.end(),
                               [&](const Target& t) {
                                 return t.name == "traffic light" &&
                                        std::abs(t.box[0] + t.box[2] / 2.0 - r[0]) < reach &&
                                        std::abs(t.box[1] + t.box[3] / 2.0 - r[1]) < reach;
                               }),
                out.end());
      Target t;
      t.name = "traffic light";
      t.label = "traffic light ?m";
      t.box = {static_cast<int>(r[0] - r[2] / 2), static_cast<int>(r[1] - r[3] / 2), static_cast<int>(r[2]),
               static_cast<int>(r[3])};
      t.confidence = 1.0f;
      t.attributes.emplace_back("lamp", colour);
      t.attributes.emplace_back("distance_m", NAN);
      t.attributes.emplace_back("disparity_px", 0.0);
      t.attributes.emplace_back("disparity_iqr_px", 0.0);
      t.attributes.emplace_back("patches", 0);
      out.push_back(std::move(t));
    }
  }
  if (set_.blob_lamps && horizon_ > 0) {  // lit lamps found by their own look where the detector found no traffic light
    const int top = static_cast<int>(horizon_) / 2 * 2;
    cv::Mat upper;
    cv::cvtColorTwoPlane(left.rowRange(0, top), uv.rowRange(0, top / 2), upper, cv::COLOR_YUV2BGR_NV12);
    for (const LampBlob& lamp : find_lamps(upper, horizon_)) {
      const double cx = lamp.x + lamp.w / 2.0, cy = lamp.y + lamp.h / 2.0;
      bool known = false;
      for (const RawBox& b : boxes)
        if (b.cls == kTrafficLight && b.x0 - 2 <= cx && cx <= b.x1 + 2 && b.y0 - 2 <= cy && cy <= b.y1 + 2)
          known = true;
      if (known) continue;
      Target t;  // a lamp says nothing about its head: the box is the lamp's, one pixel taller than wide (neither
                 // upright nor overhead)
      t.name = "traffic light";
      t.label = "traffic light ?m";
      t.box = {lamp.x, lamp.y, lamp.w, lamp.w + 1};
      t.confidence = static_cast<float>(lamp.score);
      t.attributes.emplace_back("lamp", lamp.colour);
      t.attributes.emplace_back("distance_m", NAN);
      t.attributes.emplace_back("disparity_px", 0.0);
      t.attributes.emplace_back("disparity_iqr_px", 0.0);
      t.attributes.emplace_back("patches", 0);
      out.push_back(std::move(t));
    }
  }
  return out;
}

}  // namespace parallax
