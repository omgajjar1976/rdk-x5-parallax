#include "parallax_car/stereo_geom.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numeric>
#include <opencv2/imgproc.hpp>

#include "parallax_car/numeric.hpp"
#include "parallax_car/zoom.hpp"

// The per-box matcher shared with the Python nodes: src/native/box_disparity.cpp
extern "C" int parallax_box_disparity(const uint8_t* L, const uint8_t* R, int h, int w, int stride, const double* box,
                                      int max_disp, int half, double min_std, double min_ncc, int grid, double* out);

namespace parallax {

Disparity box_disparity(const cv::Mat& left, const cv::Mat& right, const double box[4], int max_disp) {
  CV_Assert(left.type() == CV_8UC1 && right.type() == CV_8UC1 && left.size() == right.size());
  CV_Assert(left.step[0] == right.step[0]);
  double out[2] = {0, 0};
  constexpr int half = 7, grid = 7;
  constexpr double min_std = 12.0, min_ncc = 0.75;
  const int n = parallax_box_disparity(left.data, right.data, left.rows, left.cols, static_cast<int>(left.step[0]), box,
                                       max_disp, half, min_std, min_ncc, grid, out);
  Disparity d;
  d.patches = std::max(n, 0);
  if (n >= 5) {
    d.median = out[0];
    d.iqr = out[1];
  }
  return d;
}

int search_px(double fx_b, double min_distance_m, int full) {
  if (fx_b == 0.0 || min_distance_m <= 0) return full;
  return std::min(full, static_cast<int>(fx_b / min_distance_m) + 2);
}

namespace {
// One direction: out[2i] = (3 in[i] + in[i-1] + 2) / 4, out[2i+1] = (3 in[i] + in[i+1] + 2) / 4, edges repeated.
void up_rows(const cv::Mat& src, cv::Mat& dst) {  // doubles the number of rows
  const int channels = src.channels(), width = src.cols * channels;
  dst.create(src.rows * 2, src.cols, src.type());
  for (int r = 0; r < src.rows; ++r) {
    const uint8_t* mid = src.ptr<uint8_t>(r);
    const uint8_t* before = src.ptr<uint8_t>(std::max(r - 1, 0));
    const uint8_t* after = src.ptr<uint8_t>(std::min(r + 1, src.rows - 1));
    uint8_t* even = dst.ptr<uint8_t>(2 * r);
    uint8_t* odd = dst.ptr<uint8_t>(2 * r + 1);
    for (int i = 0; i < width; ++i) {
      even[i] = static_cast<uint8_t>((3 * mid[i] + before[i] + 2) >> 2);
      odd[i] = static_cast<uint8_t>((3 * mid[i] + after[i] + 2) >> 2);
    }
  }
}
}  // namespace

cv::Mat zoom2x(const cv::Mat& src) {
  CV_Assert(src.depth() == CV_8U);
  // columns first, then rows, each plane on its own (the Python version does the same, in the same order)
  std::vector<cv::Mat> planes, out_planes;
  cv::split(src, planes);
  for (const cv::Mat& plane : planes) {
    cv::Mat t, wide_t, wide, tall;
    cv::transpose(plane, t);
    up_rows(t, wide_t);
    cv::transpose(wide_t, wide);
    up_rows(wide, tall);
    out_planes.push_back(tall);
  }
  cv::Mat out;
  cv::merge(out_planes, out);
  return out;
}

TileRect tile_rect(int k, int width, int height) {
  const int tw = width / 2;
  return {(width / 4) * (k % kTileCount), static_cast<int>(std::lround(height * 40.0 / 352.0)), tw,
          static_cast<int>(tw * 0.6)};
}

void tile_boxes_back(std::vector<RawBox>& boxes, const TileRect& rect) {
  for (RawBox& b : boxes) {
    b.x0 = b.x0 / kTileZoom + static_cast<float>(rect.x);
    b.y0 = b.y0 / kTileZoom + static_cast<float>(rect.y);
    b.x1 = b.x1 / kTileZoom + static_cast<float>(rect.x);
    b.y1 = b.y1 / kTileZoom + static_cast<float>(rect.y);
  }
}

void decode_level(const float* cls, const float* box, int cells, int grid_width, int classes, int stride, float score,
                  std::vector<RawBox>& out) {
  const double threshold = -std::log(1.0 / score - 1.0);
  for (int i = 0; i < cells; ++i) {
    const float* c = cls + static_cast<size_t>(i) * classes;
    const int best = static_cast<int>(std::max_element(c, c + classes) - c);
    if (!(c[best] >= threshold)) continue;
    const float* b = box + static_cast<size_t>(i) * 64;
    float ltrb[4];
    for (int side = 0; side < 4; ++side) {  // distribution focal loss: softmax over 16 bins, expected value
      const float* bins = b + 16 * side;
      const float top = *std::max_element(bins, bins + 16);
      float sum = 0, weighted = 0;
      for (int k = 0; k < 16; ++k) {
        const float e = std::exp(bins[k] - top);
        sum += e;
        weighted += e * static_cast<float>(k);
      }
      ltrb[side] = weighted / sum;
    }
    const float gx = static_cast<float>(i % grid_width) + 0.5f, gy = static_cast<float>(i / grid_width) + 0.5f;
    const auto s = static_cast<float>(stride);
    out.push_back({(gx - ltrb[0]) * s, (gy - ltrb[1]) * s, (gx + ltrb[2]) * s, (gy + ltrb[3]) * s, best,
                   1.0f / (1.0f + std::exp(-c[best]))});
  }
}

std::vector<RawBox> nms(const std::vector<RawBox>& boxes, double iou_threshold) {
  std::vector<size_t> order(boxes.size());
  std::iota(order.begin(), order.end(), size_t{0});
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return boxes[a].score > boxes[b].score; });
  std::vector<RawBox> kept;
  for (size_t i : order) {
    const RawBox& b = boxes[i];
    const bool suppressed = std::any_of(kept.begin(), kept.end(), [&](const RawBox& k) {
      if (k.cls != b.cls) return false;
      const double w = std::min<double>(b.x1, k.x1) - std::max<double>(b.x0, k.x0);
      const double h = std::min<double>(b.y1, k.y1) - std::max<double>(b.y0, k.y0);
      const double both = std::max(w, 0.0) * std::max(h, 0.0);
      const double either = (static_cast<double>(b.x1) - b.x0) * (static_cast<double>(b.y1) - b.y0) +
                            (static_cast<double>(k.x1) - k.x0) * (static_cast<double>(k.y1) - k.y0) - both;
      return either > 0 && both / either > iou_threshold;
    });
    if (!suppressed) kept.push_back(b);
  }
  return kept;
}

void scale_boxes_back(std::vector<RawBox>& boxes, int image_w, int image_h, int input_w, int input_h) {
  const double scale = std::min(static_cast<double>(input_w) / image_w, static_cast<double>(input_h) / image_h);
  const auto pad_w = static_cast<float>((input_w - image_w * scale) / 2);
  const auto pad_h = static_cast<float>((input_h - image_h * scale) / 2);
  const auto s = static_cast<float>(scale);
  const auto w = static_cast<float>(image_w), h = static_cast<float>(image_h);
  for (RawBox& b : boxes) {
    b.x0 = std::clamp((b.x0 - pad_w) / s, 0.0f, w);
    b.x1 = std::clamp((b.x1 - pad_w) / s, 0.0f, w);
    b.y0 = std::clamp((b.y0 - pad_h) / s, 0.0f, h);
    b.y1 = std::clamp((b.y1 - pad_h) / s, 0.0f, h);
  }
}

void letterbox_nv12(const cv::Mat& y, const cv::Mat& uv, int input_h, int input_w, cv::Mat& out) {
  const int w = y.cols, h = y.rows;
  const double s = std::min(static_cast<double>(input_w) / w, static_cast<double>(input_h) / h);
  const int nw = static_cast<int>(w * s) / 2 * 2, nh = static_cast<int>(h * s) / 2 * 2;
  const int top = (input_h - nh) / 2 / 2 * 2, left = (input_w - nw) / 2 / 2 * 2;
  out.create(input_h * 3 / 2, input_w, CV_8U);
  out.rowRange(0, input_h).setTo(127);
  out.rowRange(input_h, out.rows).setTo(128);
  cv::Mat out_y = out(cv::Rect(left, top, nw, nh));
  cv::Mat planes(input_h / 2, input_w / 2, CV_8UC2, out.ptr(input_h));
  cv::Mat out_uv = planes(cv::Rect(left / 2, top / 2, nw / 2, nh / 2));
  if (nw == w / 2 && nh == h / 2) {  // an exact 2x downscale is a strided copy
    for (int r = 0; r < nh; ++r) {
      const uint8_t* src = y.ptr(2 * r);
      uint8_t* dst = out_y.ptr(r);
      for (int c = 0; c < nw; ++c) dst[c] = src[2 * c];
    }
    for (int r = 0; r < nh / 2; ++r) {
      const auto* src = uv.ptr<cv::Vec2b>(2 * r);
      auto* dst = out_uv.ptr<cv::Vec2b>(r);
      for (int c = 0; c < nw / 2; ++c) dst[c] = src[2 * c];
    }
  } else {
    cv::resize(y, out_y, out_y.size(), 0, 0, cv::INTER_AREA);
    cv::resize(uv, out_uv, out_uv.size(), 0, 0, cv::INTER_AREA);
  }
}

std::vector<uint8_t> bgr_pair_to_nv12(const cv::Mat& left, const cv::Mat& right) {
  cv::Mat both, i420;
  cv::vconcat(left, right, both);
  cv::cvtColor(both, i420, cv::COLOR_BGR2YUV_I420);
  const size_t luma = static_cast<size_t>(both.cols) * both.rows;
  std::vector<uint8_t> out(luma * 3 / 2);
  const uint8_t* src = i420.data;
  std::memcpy(out.data(), src, luma);
  for (size_t i = 0; i < luma / 4; ++i) {
    out[luma + 2 * i] = src[luma + i];                 // U
    out[luma + 2 * i + 1] = src[luma + luma / 4 + i];  // V
  }
  return out;
}

double net_distance(const cv::Mat& depth_mm, const int box[4]) {
  const int x = box[0], y = box[1], w = box[2], h = box[3];
  // the central part of the box, so background seen around the object does not win
  const int r0 = y + static_cast<int>(0.2 * h);
  const int r1 = y + std::max(static_cast<int>(0.8 * h), static_cast<int>(0.2 * h) + 1);
  const int c0 = x + static_cast<int>(0.2 * w);
  const int c1 = x + std::max(static_cast<int>(0.8 * w), static_cast<int>(0.2 * w) + 1);
  std::vector<uint16_t> valid;
  size_t total = 0;
  for (int r = std::max(r0, 0); r < std::min(r1, depth_mm.rows); ++r) {
    for (int c = std::max(c0, 0); c < std::min(c1, depth_mm.cols); ++c) {
      ++total;
      const uint16_t v = depth_mm.at<uint16_t>(r, c);
      if (v > 300 && v < 65000) valid.push_back(v);
    }
  }
  if (static_cast<double>(valid.size()) < std::max(4.0, 0.2 * static_cast<double>(total))) return NAN;
  std::sort(valid.begin(), valid.end());
  return percentile_sorted(valid, 35) / 1000.0;
}

double nearer_check(double z, const cv::Mat& depth_mm, const int box[4], double gate_m) {
  if (depth_mm.empty() || !(z < gate_m)) return z;
  const double other = net_distance(depth_mm, box);
  return std::isnan(other) ? z : std::min(z, other);
}

}  // namespace parallax
