#include "parallax_car/lane_geom.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

#include "parallax_car/car.hpp"
#include "parallax_car/numeric.hpp"

namespace parallax {
namespace {
constexpr double kHalfBelowM = 0.69, kHalfAboveM = 0.71;    // a fit this far from half the width is not ours
constexpr double kXMin = 7.0, kXMax = 25.0, kXStep = 0.25;  // nearer than 7 m the bonnet hides the road
constexpr double kYMax = 10.0, kYStep = 0.05;
constexpr double kMarkM = 0.6;  // marks narrower than this are lane lines
constexpr double kMaskMarkM =
    1.0;  // a network draws a line wider than its paint; a stop line or crossing is far wider still
constexpr double kAcrossShare = 0.4,
                 kAcrossWidth = 0.7;    // a mask row lit over this much of the lane's middle is paint ACROSS our lane
constexpr double kAcrossMarginM = 0.5;  // (a stop line): the lines are fitted up to this far before it
constexpr int kAcquireAfter =
    4;  // frames without a lane before the search widens around the last fit (1.5 m off after a turn, but still
// the best guide to WHICH lane: the one next to it is 5.4 m away)
constexpr int kContrast = 40;       // grey levels above the road around a mark
constexpr double kLaneHoldS = 1.0;  // steer on the last good lane this long
}  // namespace

double centre_y(const LaneFit& f, double x) { return f[0] + f[1] * x + f[2] * x * x; }

double pure_pursuit(const LaneFit& fit, double speed_mps) {
  const double reach = std::min(std::max(1.5 * speed_mps, 7.0), 12.0);
  const double y = centre_y(fit, reach);
  const double angle = std::atan2(2.0 * car::kWheelbaseM * y, reach * reach + y * y);
  return std::min(std::max(angle, -car::kMaxSteerRad), car::kMaxSteerRad);
}

std::optional<double> steering(const std::optional<LaneFit>& fit, double fit_age_s, double speed_mps) {
  if (!fit || !(0.0 <= fit_age_s && fit_age_s <= kLaneHoldS)) return std::nullopt;
  return pure_pursuit(*fit, speed_mps);
}

std::optional<LaneFit> lane_for(const std::optional<StampedLane>& lane, double image_stamp) {
  if (lane && std::abs(image_stamp - lane->stamp) <= kLaneHoldS) return lane->fit;
  return std::nullopt;
}

LaneTracker::LaneTracker(double fx, double fy, double cx, double cy, double cam_height_m, double cam_forward_m,
                         double cam_left_m, double lane_width_m)
    : half_(lane_width_m / 2), xs_(arange(kXMin, kXMax + 1e-6, kXStep)), ys_(arange(kYMax, -kYMax - 1e-6, -kYStep)) {
  const int rows = static_cast<int>(xs_.size()), cols = static_cast<int>(ys_.size());
  map_u_.create(rows, cols, CV_32F);
  map_v_.create(rows, cols, CV_32F);
  for (int r = 0; r < rows; ++r) {
    const double z = xs_[r] - cam_forward_m;
    for (int c = 0; c < cols; ++c) {  // column 0 is the leftmost
      map_u_.at<float>(r, c) = static_cast<float>(cx - fx * (ys_[c] - cam_left_m) / z);
      map_v_.at<float>(r, c) = static_cast<float>(cy + fy * cam_height_m / z);
    }
  }
  kernel_ = cv::Mat::ones(1, static_cast<int>(kMarkM / kYStep) | 1, CV_8U);
}

// the middle of every run of top-view pixels above `above` across the road that is narrow enough to be a line
std::vector<LaneTracker::Mark> LaneTracker::runs(const cv::Mat& top, int above, double widest_m) const {
  std::vector<Mark> out;
  for (int r = 0; r < top.rows; ++r) {
    const uint8_t* row = top.ptr<uint8_t>(r);
    int start = -1;
    for (int c = 0; c <= top.cols; ++c) {
      const bool on = c < top.cols && row[c] > above;
      if (on && start < 0) start = c;
      if (!on && start >= 0) {
        if ((c - start) * kYStep <= widest_m) out.push_back({xs_[r], kYMax - (start + c - 1) / 2.0 * kYStep});
        start = -1;
      }
    }
  }
  return out;
}

// (x, y) road points on thin bright marks
std::vector<LaneTracker::Mark> LaneTracker::marks(const cv::Mat& grey) const {
  cv::Mat top, ridge;
  cv::remap(grey, top, map_u_, map_v_, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
  cv::morphologyEx(top, ridge, cv::MORPH_TOPHAT, kernel_);
  return runs(ridge, kContrast, kMarkM);
}

// road points on the lines of a network's mask, up to the first paint across our lane (inside a junction the network
// also marks crossings and stray stripes, which are not our lines)
std::vector<LaneTracker::Mark> LaneTracker::mask_marks(const cv::Mat& mask) const {
  cv::Mat top;
  cv::remap(mask, top, map_u_, map_v_, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
  std::vector<Mark> points = runs(top, 0, kMaskMarkM);
  const LaneFit fit = fit_.value_or(LaneFit{0.0, 0.0, 0.0, half_});
  for (int r = 0; r < top.rows; ++r) {
    const double centre = centre_y(fit, xs_[r]);
    const uint8_t* row = top.ptr<uint8_t>(r);
    int middle = 0, lit = 0;
    for (int c = 0; c < top.cols; ++c) {
      if (std::abs(ys_[c] - centre) >= kAcrossWidth * fit[3]) continue;
      ++middle;
      lit += row[c] > 0;
    }
    if (lit <= kAcrossShare * std::max(middle, 1)) continue;
    const double cut = xs_[r] - kAcrossMarginM;
    points.erase(std::remove_if(points.begin(), points.end(), [cut](const Mark& m) { return m.x >= cut; }),
                 points.end());
    break;
  }
  return points;
}

std::optional<LaneFit> LaneTracker::update(const cv::Mat& grey, const cv::Mat& mask) {
  from_network_ = false;
  if (!mask.empty()) {
    if (const auto fit = fit_points(mask_marks(mask))) {
      from_network_ = true;
      return fit;
    }
  }
  const auto fit = fit_points(marks(grey));
  if (!fit) ++misses_;
  return fit;
}

std::optional<LaneFit> LaneTracker::fit_points(const std::vector<Mark>& points) {
  const bool acquiring = misses_ >= kAcquireAfter;  // lost for a while: look wider around the last fit
  LaneFit fit = fit_.value_or(LaneFit{0.0, 0.0, 0.0, half_});
  const LaneFit prior = fit;
  const double hold[4] = {0.3, 20.0, 2000.0, 60.0};  // how strongly c0, c1, c2, half are held to the last fit
  std::optional<std::pair<int, double>> good;
  const std::pair<double, double> normal[] = {{11.0, 1.1}, {14.0, 0.9}, {18.0, 0.7}, {kXMax, 0.6}, {kXMax, 0.4}};
  const std::pair<double, double> wide[] = {{11.0, 2.2}, {14.0, 1.6}, {18.0, 1.1}, {kXMax, 0.7}, {kXMax, 0.4}};
  const std::pair<double, double>* passes = acquiring ? wide : normal;
  for (int pass = 0; pass < 5; ++pass) {
    const auto [reach, gate] = passes[pass];
    cv::Matx44d lhs = cv::Matx44d::zeros();
    cv::Vec4d rhs(0, 0, 0, 0);
    int count = 0;
    double x_min = 0, x_max = 0;
    for (const Mark& p : points) {
      if (p.x > reach) continue;
      const double off = p.y - (fit[0] + fit[1] * p.x + fit[2] * p.x * p.x);
      const double side = std::abs(off - fit[3]) < gate ? 1.0 : (std::abs(off + fit[3]) < gate ? -1.0 : 0.0);
      if (side == 0.0) continue;
      const double a[4] = {1.0, p.x, p.x * p.x, side};
      double predicted = 0;
      for (int i = 0; i < 4; ++i) predicted += a[i] * fit[i];
      const double w = 1.0 / std::max(1.0, std::abs(p.y - predicted) / 0.15);  // Huber weights against stray marks
      for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) lhs(i, j) += a[i] * w * a[j];
        rhs[i] += a[i] * w * p.y;
      }
      x_min = count ? std::min(x_min, p.x) : p.x;
      x_max = count ? std::max(x_max, p.x) : p.x;
      ++count;
    }
    if (count < 6 || x_max - x_min < 3.0) continue;
    for (int i = 0; i < 4; ++i) {
      lhs(i, i) += hold[i];
      rhs[i] += hold[i] * prior[i];
    }
    const cv::Vec4d solved = lhs.solve(rhs, cv::DECOMP_LU);
    fit = {solved[0], solved[1], solved[2], solved[3]};
    good = {count, x_max - x_min};
  }
  if (!good || good->first < 12 || good->second < 6.0 ||
      !(half_ - kHalfBelowM < fit[3] && fit[3] < half_ + kHalfAboveM)) {
    return std::nullopt;
  }
  misses_ = 0;
  fit_ = fit;
  return fit;
}

std::optional<LaneFit> LaneMemory::predict(const Pose& pose, double t) const {
  if (!anchor_) return std::nullopt;
  const Anchor& a = *anchor_;
  if (t - a.t > kHoldS || std::hypot(pose.x - a.pose.x, pose.y - a.pose.y) > kHoldM) return std::nullopt;
  constexpr double kExtendFrom = 25.0;  // the camera fits the lane this far; beyond it the lane is carried on straight
  const double c0 = std::cos(a.pose.heading), s0 = std::sin(a.pose.heading), c = std::cos(pose.heading),
               s = std::sin(pose.heading);
  std::vector<std::array<double, 2>> points;
  for (double x = 0.0; x <= kExtendFrom + kHoldM + 1e-9; x += 1.0) {
    const double near = std::min(x, kExtendFrom);
    const double y =
        a.fit[0] + a.fit[1] * near + a.fit[2] * near * near + (x - near) * (a.fit[1] + 2 * a.fit[2] * kExtendFrom);
    const double wx = a.pose.x + c0 * x - s0 * y, wy = a.pose.y + s0 * x + c0 * y;
    const double dx = wx - pose.x, dy = wy - pose.y;
    const double px = c * dx + s * dy, py = -s * dx + c * dy;
    if (px >= 0.0 && px <= 25.0) points.push_back({px, py});
  }
  if (points.size() < 8 || points.back()[0] - points.front()[0] < 8.0) return std::nullopt;
  // least squares for y = c0 + c1 x + c2 x^2 (the normal equations)
  cv::Matx33d lhs = cv::Matx33d::zeros();
  cv::Vec3d rhs(0, 0, 0);
  for (const auto& p : points) {
    const double row[3] = {1.0, p[0], p[0] * p[0]};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) lhs(i, j) += row[i] * row[j];
      rhs[i] += row[i] * p[1];
    }
  }
  const cv::Vec3d solved = lhs.solve(rhs, cv::DECOMP_LU);
  return LaneFit{solved[0], solved[1], solved[2], a.fit[3]};
}

double LaneMemory::differs(const LaneFit& camera, const LaneFit& remembered) {
  return centre_y(camera, 10.0) - centre_y(remembered, 10.0);
}

}  // namespace parallax
