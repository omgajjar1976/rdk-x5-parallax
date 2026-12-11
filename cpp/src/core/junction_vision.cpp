#include "parallax_car/junction_vision.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/imgproc.hpp>
#include <tuple>

#include "parallax_car/car.hpp"
#include "parallax_car/numeric.hpp"

namespace parallax {
namespace {
// stop line
constexpr double kXMin = 6.5, kXMax = 22.0, kXStep = 0.1, kYStep = 0.05;
constexpr double kHalfM = 2.2;   // looked at on each side of the lane centre
constexpr double kShortM = 1.1;  // paint longer than this along the road is not a stop line
constexpr int kContrast = 25;
constexpr double kCover = 0.35, kSpan = 0.75;
// lamps
constexpr double kLampSatShare = 0.8;            // of the most saturated lit pixel: only those count
constexpr int kLampPixels = 3;                   // lit pixels needed
constexpr int kLampPad = 2;                      // pixels around the detector's box
constexpr int kLampMinS = 110, kLampMinV = 170;  // a lit lamp: saturated and bright
constexpr int kLampAreaMin = 3, kLampAreaMax = 700;
constexpr double kLampFill = 0.45;  // share of its bounding box a round lamp fills
constexpr int kLampRingPx = 3;
constexpr double kLampDarkRing = 0.6,
                 kLampDarkV = 0.6;  // the housing: this share of the ring is well below the lamp's brightness
// straight lane ahead
constexpr double kArmXMin = 5.0, kArmXMax = 14.0, kArmMarkM = 0.6;
constexpr int kArmContrast = 30;
constexpr int kArmRowsBetter = 15, kArmRowsWeaker = 6;
constexpr int kBins = 201;  // offset bins of 0.1 m
}  // namespace

const char* lamp_name(int colour) {
  switch (colour) {
    case kRed:
      return "red";
    case kAmber:
      return "amber";
    case kGreen:
      return "green";
    default:
      return "unknown";
  }
}

StopLine::StopLine(double fx, double fy, double cx, double cy)
    : fx_(fx),
      fy_(fy),
      cx_(cx),
      cy_(cy),
      xs_(arange(kXMin, kXMax + 1e-6, kXStep)),
      offs_(arange(kHalfM, -kHalfM - 1e-6, -kYStep)),  // left to right
      kernel_(cv::Mat::ones(static_cast<int>(kShortM / kXStep) | 1, 1, CV_8U)) {}

std::optional<double> StopLine::find(const cv::Mat& grey, const std::optional<LaneFit>& fit) const {
  const int rows = static_cast<int>(xs_.size()), cols = static_cast<int>(offs_.size());
  cv::Mat u(rows, cols, CV_32F), v(rows, cols, CV_32F);
  for (int r = 0; r < rows; ++r) {  // each row runs at right angles to the lane, not to the car
    const double x = xs_[r];
    const double centre = fit ? centre_y(*fit, x) : 0.0;
    const double slope = fit ? (*fit)[1] + 2 * (*fit)[2] * x : 0.0;
    for (int c = 0; c < cols; ++c) {
      const double w = offs_[c];
      const double z = std::max(x - w * slope - car::kCamForwardM, 2.0);
      u.at<float>(r, c) = static_cast<float>(cx_ - fx_ * (centre + w - car::kCamLeftM) / z);
      v.at<float>(r, c) = static_cast<float>(cy_ + fy_ * car::kCamHeightM / z);
    }
  }
  cv::Mat top, marks;
  cv::remap(grey, top, u, v, cv::INTER_LINEAR, cv::BORDER_REPLICATE);  // row 0 = nearest
  cv::morphologyEx(top, marks, cv::MORPH_TOPHAT, kernel_);
  std::vector<double> cover(rows), span(rows);
  for (int r = 0; r < rows; ++r) {
    const uint8_t* line = marks.ptr<uint8_t>(r);
    int count = 0, first = -1, last = 0;
    for (int c = 0; c < cols; ++c) {
      if (line[c] <= kContrast) continue;
      ++count;
      if (first < 0) first = c;
      last = c;
    }
    cover[r] = static_cast<double>(count) / cols;
    span[r] = count ? static_cast<double>(last - first) / (cols - 1) : 0.0;
  }
  for (int r = 0; r < rows; ++r) {  // a neighbouring row must carry some of it too
    if (cover[r] >= kCover && span[r] >= kSpan &&
        ((r > 0 && cover[r - 1] >= kCover / 2) || (r + 1 < rows && cover[r + 1] >= kCover / 2)))
      return xs_[r];
  }
  return std::nullopt;
}

cv::Mat lamp_crop(const cv::Mat& bgr, const float box[4]) {
  const int x0 = static_cast<int>(box[0]), y0 = static_cast<int>(box[1]);
  const int x1 = static_cast<int>(box[2]), y1 = static_cast<int>(box[3]);
  const int c0 = std::min(std::max(x0 - kLampPad, 0), bgr.cols), c1 = std::min(x1 + 1 + kLampPad, bgr.cols);
  const int r0 = std::min(std::max(y0 - kLampPad, 0), bgr.rows), r1 = std::min(y1 + 1 + kLampPad, bgr.rows);
  if (c1 <= c0 || r1 <= r0) return {};
  return bgr(cv::Range(r0, r1), cv::Range(c0, c1));
}

std::vector<LampBlob> find_lamps(const cv::Mat& bgr_in, double horizon) {
  std::vector<LampBlob> out;
  if (bgr_in.empty()) return out;
  cv::Mat bgr = bgr_in;
  if (horizon >= 0) {
    const int rows = std::min(static_cast<int>(horizon), bgr_in.rows);
    if (rows <= 0) return out;
    bgr = bgr_in.rowRange(0, rows);
  }
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  struct Band {
    int colour;
    bool (*in)(int);
  };
  const Band bands[] = {{kRed, [](int h) { return h < 8 || h > 165; }},
                        {kAmber, [](int h) { return h >= 12 && h <= 35; }},
                        {kGreen, [](int h) { return h >= 45 && h <= 100; }}};
  for (const Band& band : bands) {
    cv::Mat mask(hsv.rows, hsv.cols, CV_8U, cv::Scalar(0));
    for (int r = 0; r < hsv.rows; ++r)
      for (int c = 0; c < hsv.cols; ++c) {
        const cv::Vec3b p = hsv.at<cv::Vec3b>(r, c);
        if (p[1] >= kLampMinS && p[2] >= kLampMinV && band.in(p[0])) mask.at<uint8_t>(r, c) = 1;
      }
    cv::Mat labels, stats, centroids;
    const int count = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8);
    for (int i = 1; i < count; ++i) {
      const int x = stats.at<int>(i, cv::CC_STAT_LEFT), y = stats.at<int>(i, cv::CC_STAT_TOP);
      const int w = stats.at<int>(i, cv::CC_STAT_WIDTH), h = stats.at<int>(i, cv::CC_STAT_HEIGHT);
      const int area = stats.at<int>(i, cv::CC_STAT_AREA);
      const double aspect = static_cast<double>(w) / h;
      if (area < kLampAreaMin || area > kLampAreaMax || aspect < 0.4 || aspect > 2.5 || area < kLampFill * w * h)
        continue;
      const int x0 = std::max(x - kLampRingPx, 0), y0 = std::max(y - kLampRingPx, 0);
      const int x1 = std::min(x + w + kLampRingPx, hsv.cols), y1 = std::min(y + h + kLampRingPx, hsv.rows);
      double lamp_v = 0;
      int lamp_n = 0;
      for (int r = y; r < y + h; ++r)
        for (int c = x; c < x + w; ++c)
          if (labels.at<int>(r, c) == i) {
            lamp_v += hsv.at<cv::Vec3b>(r, c)[2];
            ++lamp_n;
          }
      lamp_v /= lamp_n;
      int ring = 0, dark = 0;
      for (int r = y0; r < y1; ++r)
        for (int c = x0; c < x1; ++c)
          if (labels.at<int>(r, c) != i) {
            ++ring;
            if (hsv.at<cv::Vec3b>(r, c)[2] < kLampDarkV * lamp_v) ++dark;
          }
      const double share = ring ? static_cast<double>(dark) / ring : 0.0;
      if (share >= kLampDarkRing)
        out.push_back({x, y, w, h, band.colour, std::round(share * area / (w * h) * 1000.0) / 1000.0});
    }
  }
  return out;
}

// The lit lamp of an arrow head by WHERE it is, for when its colour is lost (a lit green arrow renders almost white at
// 22 x 8 px). Same as junction_vision.py lit_lamp_position: glyph pixels (V >= 70 with the dark housing, V < 60, around
// them) grouped by column into lamps; the brightest lamp (V >= 130 and 25 above the others) is the lit one: first =
// red, last = green, between = amber. 0: fewer than two lamps, or none brighter.
int lit_lamp_position(const cv::Mat& bgr) {
  constexpr int kDarkV = 60, kGlyphV = 70, kLitV = 130, kLeadV = 25, kGapPx = 2;
  constexpr float kSurround = 0.55f;
  if (bgr.empty()) return kNoLamp;
  cv::Mat hsv, v, dark, share;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  cv::extractChannel(hsv, v, 2);
  cv::Mat(v < kDarkV).convertTo(dark, CV_32F, 1.0 / 255.0);
  cv::blur(dark, share, cv::Size(7, 7));
  std::vector<std::pair<int, int>> glyph;  // (x, y)
  for (int y = 0; y < v.rows; ++y)
    for (int x = 0; x < v.cols; ++x)
      if (v.at<uchar>(y, x) >= kGlyphV && share.at<float>(y, x) >= kSurround) glyph.push_back({x, y});
  if (glyph.size() < 4) return kNoLamp;
  std::stable_sort(glyph.begin(), glyph.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<int> peaks{0};
  for (size_t i = 0; i < glyph.size(); ++i) {
    if (i > 0 && glyph[i].first - glyph[i - 1].first > kGapPx) peaks.push_back(0);
    peaks.back() = std::max<int>(peaks.back(), v.at<uchar>(glyph[i].second, glyph[i].first));
  }
  if (peaks.size() < 2) return kNoLamp;
  size_t best = 0;
  for (size_t k = 1; k < peaks.size(); ++k)
    if (peaks[k] > peaks[best]) best = k;
  int others = 0;
  for (size_t k = 0; k < peaks.size(); ++k)
    if (k != best) others = std::max(others, peaks[k]);
  if (peaks[best] < kLitV || peaks[best] - others < kLeadV) return kNoLamp;
  return best == 0 ? kRed : (best + 1 == peaks.size() ? kGreen : kAmber);
}

int read_region(const cv::Mat& bgr, double u, double v, double w, double h) {
  constexpr int kScale = 3;
  constexpr double kReach = 1.6;  // over the head's own size, and a margin
  const int half = static_cast<int>(kReach * std::max(w, h)) + 8;
  const int x0 = std::max(static_cast<int>(u) - half, 0), y0 = std::max(static_cast<int>(v) - half, 0);
  const int x1 = std::min(static_cast<int>(u) + half, bgr.cols), y1 = std::min(static_cast<int>(v) + half, bgr.rows);
  if (x1 - x0 < 4 || y1 - y0 < 4) return kNoLamp;
  cv::Mat big;
  cv::resize(bgr(cv::Range(y0, y1), cv::Range(x0, x1)), big, cv::Size(), kScale, kScale, cv::INTER_LINEAR);
  const std::vector<LampBlob> blobs = find_lamps(big);
  if (!blobs.empty()) {
    const LampBlob* best = &blobs[0];
    for (const LampBlob& b : blobs)
      if (b.score * b.w * b.h > best->score * best->w * best->h) best = &b;
    return best->colour;
  }
  const int by_colour = lamp_colour(big);
  return by_colour ? by_colour : lit_lamp_position(bgr(cv::Range(y0, y1), cv::Range(x0, x1)));
}

int head_colour(const cv::Mat& bgr, const float box[4]) {
  const cv::Mat crop = lamp_crop(bgr, box);
  const int colour = lamp_colour(crop);
  if (colour) return colour;  // the pixel count first; the blob finder only where it finds nothing
  const std::vector<LampBlob> blobs = find_lamps(crop);
  if (blobs.empty()) return kNoLamp;
  const LampBlob* best = &blobs[0];
  for (const LampBlob& b : blobs)
    if (b.score * b.w * b.h > best->score * best->w * best->h) best = &b;
  return best->colour;
}

int lamp_colour(const cv::Mat& bgr) {
  if (bgr.empty()) return kNoLamp;
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  int n[4] = {0, 0, 0, 0};
  const auto in_band = [](int h) {
    return h < 8 || h > 165 || (h >= 12 && h <= 35) || (h >= 45 && h <= 100);
  };              // a lamp's hues
  int s_max = 0;  // a lit lamp is the most saturated of those: a red brick wall behind a small green lamp is not (other
                  // hues do not compete)
  for (int r = 0; r < hsv.rows; ++r) {
    for (int c = 0; c < hsv.cols; ++c) {
      const cv::Vec3b p = hsv.at<cv::Vec3b>(r, c);
      if (p[1] > 70 && p[2] > 110 && in_band(p[0])) s_max = std::max(s_max, static_cast<int>(p[1]));
    }
  }
  for (int r = 0; r < hsv.rows; ++r) {
    for (int c = 0; c < hsv.cols; ++c) {
      const cv::Vec3b p = hsv.at<cv::Vec3b>(r, c);
      const int h = p[0];
      if (!(p[1] > 70 && p[2] > 110)) continue;  // unlit lamps, housing and sky are dimmer or paler
      if (p[1] < kLampSatShare * s_max) continue;
      if (h < 8 || h > 165) ++n[kRed];
      if (h >= 12 && h <= 35) ++n[kAmber];
      if (h >= 45 && h <= 100) ++n[kGreen];
    }
  }
  int best = kRed;
  if (n[kAmber] > n[best]) best = kAmber;
  if (n[kGreen] > n[best]) best = kGreen;
  const int total = n[kRed] + n[kAmber] + n[kGreen];
  return (n[best] >= kLampPixels && n[best] >= 0.7 * total) ? best : kNoLamp;
}

int overhead_colour(const std::vector<Head>& heads, double centre_x) {
  const Head* best = nullptr;
  for (const Head& head : heads) {
    if (head.box[2] >= head.box[3] && head.box[0] + head.box[2] / 2.0 > centre_x && head.colour &&
        (!best || head.box[0] > best->box[0]))
      best = &head;
  }
  return best ? best->colour : kNoLamp;
}

int straight_signal(const std::vector<Head>& heads, double centre_x) {
  // all upright heads (>= 1.5 times as tall as wide) must show the same readable colour: guessing which one is ours
  // once ran a red light (6 Dec), that needs the map
  int colour = kNoLamp;
  for (const Head& head : heads) {
    if (head.box[3] < 1.5 * head.box[2] || head.colour == kNoLamp) continue;
    if (colour != kNoLamp && colour != head.colour) return kNoLamp;
    colour = head.colour;
  }
  if (colour == kNoLamp) return kNoLamp;
  const int over = overhead_colour(heads, centre_x);  // must not contradict it
  return (over == kNoLamp || over == colour) ? colour : kNoLamp;
}

ArmLine::ArmLine(double fx, double fy, double cx, double cy)
    : xs_(arange(kArmXMin, kArmXMax + 1e-6, 0.1)),
      ys_(arange(8.0, -8.0 - 1e-6, -0.05)),
      slopes_(arange(-0.25, 0.2501, 0.005)),
      halves_(arange(2.4, 3.001, 0.05)) {
  const int rows = static_cast<int>(xs_.size()), cols = static_cast<int>(ys_.size());
  map_u_.create(rows, cols, CV_32F);
  map_v_.create(rows, cols, CV_32F);
  for (int r = 0; r < rows; ++r) {
    const double z = xs_[r] - car::kCamForwardM;
    for (int c = 0; c < cols; ++c) {
      map_u_.at<float>(r, c) = static_cast<float>(cx - fx * (ys_[c] - car::kCamLeftM) / z);
      map_v_.at<float>(r, c) = static_cast<float>(cy + fy * car::kCamHeightM / z);
    }
  }
  kernel_ = cv::Mat::ones(1, static_cast<int>(kArmMarkM / 0.05) | 1, CV_8U);
}

// the best pair of lines over these slopes: rows with paint at centre +h and -h
std::optional<ArmLine::Best> ArmLine::best_of(const std::vector<int>& row, const std::vector<double>& x,
                                              const std::vector<double>& y, const std::vector<double>& slopes) const {
  const size_t n = slopes.size(), rows_n = xs_.size();
  std::vector<std::vector<int>> rows(n, std::vector<int>(kBins, 0));  // (slope, offset): image rows with paint
  std::vector<uint8_t> seen(rows_n * kBins);
  for (size_t s = 0; s < n; ++s) {
    std::fill(seen.begin(), seen.end(), 0);
    for (size_t p = 0; p < x.size(); ++p) {
      const int k = std::clamp(static_cast<int>(std::nearbyint((y[p] - slopes[s] * x[p]) / 0.1)) + 100, 0, kBins - 1);
      seen[static_cast<size_t>(row[p]) * kBins + k] = 1;
    }
    for (size_t r = 0; r < rows_n; ++r) {
      uint8_t* line = seen.data() + r * kBins;
      line[0] = line[kBins - 1] = 0;  // the clipped ends are not paint
      for (int k = 0; k < kBins; ++k)
        rows[s][k] += line[k] | (k > 0 ? line[k - 1] : 0) | (k + 1 < kBins ? line[k + 1] : 0);
    }
  }
  std::optional<Best> best;
  for (double half : halves_) {
    const int h = static_cast<int>(std::nearbyint(half / 0.1));
    const int width = kBins - 2 * h;
    int top = 0;
    size_t top_s = 0;
    int top_j = 0;
    for (size_t s = 0; s < n; ++s) {
      for (int j = 0; j < width; ++j) {
        const int left = rows[s][j + 2 * h], right = rows[s][j];
        const double centre = (j + h - 100) * 0.1;
        if (std::max(left, right) >= kArmRowsBetter && std::min(left, right) >= kArmRowsWeaker &&
            std::abs(centre) < 1.8 && left + right > top) {
          top = left + right;
          top_s = s;
          top_j = j;
        }
      }
    }
    if (top && (!best || top > best->score)) best = Best{top, (top_j + h - 100) * 0.1, slopes[top_s], half};
  }
  return best;
}

std::optional<ArmFit> ArmLine::find(const cv::Mat& grey) const {
  cv::Mat top, marks;
  cv::remap(grey, top, map_u_, map_v_, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
  cv::morphologyEx(top, marks, cv::MORPH_TOPHAT, kernel_);
  std::vector<int> row;
  std::vector<double> x, y;
  for (int r = 0; r < marks.rows; ++r) {
    for (int c = 0; c < marks.cols; ++c) {
      if (marks.at<uint8_t>(r, c) <= kArmContrast) continue;
      row.push_back(r);
      x.push_back(xs_[r]);
      y.push_back(ys_[c]);
    }
  }
  if (static_cast<int>(row.size()) < kArmRowsBetter + kArmRowsWeaker) return std::nullopt;
  // the slope at which the paint piles up into two lines: coarse, then fine around the best
  std::vector<double> coarse;
  for (size_t i = 0; i < slopes_.size(); i += 4) coarse.push_back(slopes_[i]);
  std::optional<Best> best = best_of(row, x, y, coarse);
  if (!best) return std::nullopt;
  std::vector<double> fine;
  for (size_t i = 0; i < 9; ++i) fine.push_back(best->b + slopes_[i] - slopes_[4]);
  if (const auto f = best_of(row, x, y, fine)) {
    if (std::tie(f->score, f->a, f->b, f->half) > std::tie(best->score, best->a, best->b, best->half)) best = f;
  }
  double a = best->a, b = best->b, half = best->half;
  for (int pass = 0; pass < 2; ++pass) {  // refine on the paint belonging to the two lines
    std::vector<double> design, target;
    int count = 0;
    for (size_t p = 0; p < x.size(); ++p) {
      const double off = y[p] - (a + b * x[p]);
      const double side = std::abs(off - half) < 0.25 ? 1.0 : (std::abs(off + half) < 0.25 ? -1.0 : 0.0);
      if (side == 0.0) continue;
      design.insert(design.end(), {1.0, x[p], side});
      target.push_back(y[p]);
      ++count;
    }
    if (count < kArmRowsBetter + kArmRowsWeaker) return std::nullopt;
    cv::Mat solved;
    cv::solve(cv::Mat(count, 3, CV_64F, design.data()), cv::Mat(count, 1, CV_64F, target.data()), solved,
              cv::DECOMP_SVD);
    a = solved.at<double>(0);
    b = solved.at<double>(1);
    half = solved.at<double>(2);
  }
  return ArmFit{a, b, half};
}

}  // namespace parallax
