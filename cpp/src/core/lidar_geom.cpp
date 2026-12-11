#include "parallax_car/lidar_geom.hpp"

#include <algorithm>
#include <cmath>

#include "parallax_car/car.hpp"
#include "parallax_car/planner.hpp"

namespace parallax {
namespace {
constexpr float kCorridorHalfM = 1.30f;            // half our width plus a margin
constexpr float kGroundZM = 0.12f, kTopZM = 2.2f;  // lower is road, higher passes over us
constexpr float kReachM = 30.0f;
constexpr float kClusterM = 0.5f;  // an object: 3 returns within half a metre of depth
constexpr size_t kMinPoints = 3;
// the road itself comes into view when the car squats on its springs: returns all within 5 cm of one height and none
// above 30 cm are road
constexpr float kRoadFlatM = 0.05f, kRoadTopM = 0.30f;
constexpr double kHistoryS = 0.8, kStillMps = 1.0;  // slower than this over the ground counts as standing
constexpr double kLostS = 0.5;                      // a silent LiDAR stops the car
constexpr double kInf = std::numeric_limits<double>::infinity();

bool in_path(const Point& p, const std::optional<LaneFit>& fit) {
  float centre = 0.0f;
  if (fit) {
    const auto c0 = static_cast<float>((*fit)[0]), c1 = static_cast<float>((*fit)[1]),
               c2 = static_cast<float>((*fit)[2]);
    const float near = std::clamp(p.x, 0.0f, 25.0f);  // the lane is fitted this far; straight on beyond
    centre = c0 + c1 * near + c2 * near * near + (p.x - near) * static_cast<float>((*fit)[1] + 50.0 * (*fit)[2]);
  }
  const auto front = static_cast<float>(car::kFrontM);
  return p.x > front && p.x < static_cast<float>(car::kFrontM + kReachM) && p.z > kGroundZM && p.z < kTopZM &&
         std::abs(p.y - centre) < kCorridorHalfM;
}
struct Ahead {
  float along;  // how far ahead: x in the lane, the distance along a path
  Point point;
};

// distance along the path from its first point, and beside it
std::pair<double, double> along_path(const Point& p, const Path& path) {
  double best_off = kInf, best_along = 0.0, start = 0.0;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const double dx = path[i + 1][0] - path[i][0], dy = path[i + 1][1] - path[i][1], length = std::hypot(dx, dy);
    const double rx = p.x - path[i][0], ry = p.y - path[i][1];
    const double t = std::clamp((rx * dx + ry * dy) / std::max(length * length, 1e-9), 0.0, 1.0);
    const double off = std::hypot(rx - t * dx, ry - t * dy);
    if (off < best_off) {
      best_off = off;
      best_along = start + t * length;
    }
    start += length;
  }
  return {best_along, best_off};
}
}  // namespace

std::optional<Obstacle> nearest(const std::vector<Point>& points, const std::optional<LaneFit>& fit, const Path& path) {
  std::vector<Ahead> p;
  for (const Point& q : points) {
    if (path.empty()) {
      if (in_path(q, fit)) p.push_back({q.x, q});
    } else if (q.z > kGroundZM && q.z < kTopZM) {
      const auto [along, beside] = along_path(q, path);
      if (beside < kCorridorHalfM && along > car::kFrontM && along < car::kFrontM + kReachM)
        p.push_back({static_cast<float>(along), q});
    }
  }
  if (p.size() < kMinPoints) return std::nullopt;
  std::stable_sort(p.begin(), p.end(), [](const Ahead& a, const Ahead& b) { return a.along < b.along; });
  for (size_t i = 0; i + kMinPoints <= p.size(); ++i) {
    if (!(p[i + kMinPoints - 1].along - p[i].along <= kClusterM)) continue;
    std::vector<float> ys;
    float height = -kInf, low = kInf;
    for (const Ahead& a : p) {
      if (a.along >= p[i].along && a.along <= p[i].along + kClusterM) {
        ys.push_back(a.point.y);
        height = std::max(height, a.point.z);
        low = std::min(low, a.point.z);
      }
    }
    if (height < kRoadTopM && height - low < kRoadFlatM) continue;  // the road
    std::sort(ys.begin(), ys.end());
    const float median = (ys[ys.size() / 2] + ys[(ys.size() - 1) / 2]) / 2;
    return Obstacle{p[i].along - static_cast<float>(car::kFrontM), median, height, static_cast<int>(ys.size())};
  }
  return std::nullopt;
}

void Guard::see(const std::optional<Obstacle>& found, double t, double ego_speed) {
  last_scan_ = t;
  gap_.reset();
  y_.reset();
  if (found) {
    gap_ = found->gap;
    y_ = found->y;
  }
  seen_.erase(std::remove_if(seen_.begin(), seen_.end(), [&](const Scan& s) { return !(t - s.t <= kHistoryS); }),
              seen_.end());
  if (!found) return;
  if (!seen_.empty() && std::abs(found->gap - seen_.back().gap) > 2.0) seen_.clear();  // a different object
  seen_.push_back({t, found->gap, ego_speed});
  object_speed_.reset();
  if (seen_.size() >= 4 && seen_.back().t - seen_.front().t >= 0.3) {
    double mt = 0, mg = 0, own = 0;
    for (const Scan& s : seen_) {
      mt += s.t;
      mg += s.gap;
      own += s.ego;
    }
    const auto n = static_cast<double>(seen_.size());
    mt /= n;
    mg /= n;
    own /= n;
    double num = 0, den = 0;
    for (const Scan& s : seen_) {
      num += (s.t - mt) * (s.gap - mg);
      den += (s.t - mt) * (s.t - mt);
    }
    object_speed_ = num / den + own;
  }
}

Guard::Cap Guard::speed_cap(double t, double ego_speed) const {
  if (!last_scan_) return {kInf, nullptr};  // no LiDAR on this car
  if (t - *last_scan_ > kLostS) return {0.0, "no lidar"};
  if (!gap_) return {kInf, nullptr};
  if (*gap_ <= Planner::stop_gap(ego_speed)) return {0.0, "lidar brake"};
  if (object_speed_ && std::abs(*object_speed_) < kStillMps) return {Planner::stop_speed(*gap_), "lidar slow"};
  return {kInf, nullptr};  // moving: the camera's following handles it
}

}  // namespace parallax
