#include "parallax_car/guidance.hpp"

#include <algorithm>
#include <cmath>

namespace parallax {

const MapLane* Guide::change_needed(const MapLane& lane) const {
  const auto& lanes = route_.lanes;
  const auto it = std::find(lanes.begin(), lanes.end(), &lane);
  if (it == lanes.end()) return nullptr;
  const size_t k = static_cast<size_t>(it - lanes.begin());
  return k < route_.links.size() && route_.links[k] == nullptr && k + 1 < lanes.size() ? lanes[k + 1] : nullptr;
}

Guide Guide::after_change(const MapLane& target, double offset, double odometer) const {
  const auto& lanes = route_.lanes;
  const size_t k = static_cast<size_t>(std::find(lanes.begin(), lanes.end(), &target) - lanes.begin());
  Route rest;
  rest.lanes.assign(lanes.begin() + static_cast<long>(k), lanes.end());
  rest.links.assign(route_.links.begin() + static_cast<long>(std::min(k, route_.links.size())), route_.links.end());
  rest.cost_s = route_.cost_s;
  rest.length_m = route_.length_m;
  return Guide(rest, offset, goal_offset_, odometer);
}


namespace {
constexpr double kFollowM = 40.0;  // the lane after the junction is added to the path this far
constexpr double kTurnRadiusM =
    7.0;  // the tightest turn the guide asks for: 1.3 times what the car can steer (5.5 m: wheelbase 3.0, 0.5 rad)
constexpr double kRightTurnRadiusM =
    6.0;  // a right turn passes its corner closely: with 7 m the car's side ran over the corner kerb
constexpr double kTurnMinAngle = 45.0 * M_PI / 180.0;  // smaller turns keep the map's own path
}  // namespace

namespace {
// the line y = c0 + c1 x seen at pose `then`, as seen at pose `now`; without both poses, as it was
std::pair<double, double> carried(double c0, double c1, const std::optional<LaneMemory::Pose>& then,
                                  const std::optional<LaneMemory::Pose>& now) {
  if (!then || !now) return {c0, c1};
  const double px = then->x - std::sin(then->heading) * c0,
               py = then->y + std::cos(then->heading) * c0;  // a point of the line
  const double c = std::cos(now->heading), s = std::sin(now->heading);
  const double x = c * (px - now->x) + s * (py - now->y), y = -s * (px - now->x) + c * (py - now->y);
  const double slope = std::tan(then->heading + std::atan(c1) - now->heading);
  return {y - x * slope, slope};
}
}  // namespace

void LanePose::see(double to_line_m, const LaneFit& fit, const std::optional<LaneMemory::Pose>& pose) {
  if (to_line_m < kPoseNearM || to_line_m > kPoseFarM) return;
  if (last_ && std::abs(to_line_m - *last_) < kEveryM) return;
  last_ = to_line_m;
  fits_.push_back({fit[0], fit[1], pose});
  if (fits_.size() > kKept) fits_.erase(fits_.begin());
}

LaneFit LanePose::fit(const LaneFit& latest, const std::optional<LaneMemory::Pose>& pose) const {
  if (fits_.empty()) return latest;
  std::vector<double> offsets, headings;
  for (const auto& f : fits_) {
    const auto [c0, c1] = carried(f.c0, f.c1, f.pose, pose);
    offsets.push_back(c0);
    headings.push_back(c1);
  }
  std::sort(offsets.begin(), offsets.end());
  std::sort(headings.begin(), headings.end());
  return {offsets[offsets.size() / 2], headings[headings.size() / 2], latest[2], latest[3]};
}

Guide::Guide(const Route& route, double start_offset, double goal_offset, double base)
    : route_(route), base_(base), start_offset_(start_offset), goal_offset_(goal_offset) {
  for (size_t i = 0; i < route.links.size(); ++i)
    if (route.links[i])
      steps_.push_back(
          {route.lanes[i], route.links[i], route.lanes[i + 1], route.links[i]->dir, route.links[i]->signalled});
}

namespace {
std::vector<double> arc_lengths(const std::vector<Point2>& shape) {
  std::vector<double> arc{0.0};
  for (size_t i = 0; i + 1 < shape.size(); ++i)
    arc.push_back(arc.back() + std::hypot(shape[i + 1][0] - shape[i][0], shape[i + 1][1] - shape[i][1]));
  return arc;
}

Point2 point_at(const std::vector<Point2>& shape, const std::vector<double>& arc, double s_at) {
  s_at = std::min(std::max(s_at, 0.0), arc.back());
  for (size_t i = 1; i < shape.size(); ++i) {
    if (arc[i] >= s_at) {
      const double span = arc[i] - arc[i - 1];
      const double f = (s_at - arc[i - 1]) / (span == 0.0 ? 1.0 : span);
      return {shape[i - 1][0] + (shape[i][0] - shape[i - 1][0]) * f,
              shape[i - 1][1] + (shape[i][1] - shape[i - 1][1]) * f};
    }
  }
  return shape.back();
}

double heading_at(const std::vector<Point2>& shape, const std::vector<double>& arc,
                  double s_at) {  // a 4 m stretch around s
  const Point2 a = point_at(shape, arc, s_at - 2.0), b = point_at(shape, arc, s_at + 2.0);
  return std::atan2(b[1] - a[1], b[0] - a[0]);
}

struct Anchor {
  Point2 stop;
  double yaw;
  size_t beyond;  // index of the first shape point beyond the stop point
};

// The map is anchored at the STOP POINT (stop_back_m before the lane's end), where the car measured its lane: the last
// metres of a lane's drawn shape may kink and must not turn the whole junction.
Anchor anchor_of(const MapLane& lane) {
  const std::vector<Point2>& shape = lane.shape;
  const std::vector<double> arc = arc_lengths(shape);
  const double s_stop = std::max(0.0, arc.back() - lane.stop_back_m);
  const auto at =
      [&](double s_at) -> std::pair<Point2, size_t> {  // the point at arc length s, and the first shape point beyond it
    for (size_t i = 1; i < shape.size(); ++i) {
      if (arc[i] >= s_at) {
        const double span = arc[i] - arc[i - 1];
        const double f = (s_at - arc[i - 1]) / (span == 0.0 ? 1.0 : span);
        return {Point2{shape[i - 1][0] + (shape[i][0] - shape[i - 1][0]) * f,
                       shape[i - 1][1] + (shape[i][1] - shape[i - 1][1]) * f},
                i};
      }
    }
    return {shape.back(), shape.size()};
  };
  const auto [stop, beyond] = at(s_stop);
  const Point2 behind = at(std::max(0.0, s_stop - 2.0)).first, ahead = at(std::min(arc.back(), s_stop + 2.0)).first;
  return {stop, std::atan2(ahead[1] - behind[1], ahead[0] - behind[0]), beyond};
}
}  // namespace

LaneFit Guide::map_fit(const GuideStep& step, double line_x, const LaneFit& fit) {
  const std::vector<Point2>& shape = step.lane->shape;
  const std::vector<double> arc = arc_lengths(shape);
  const double s_stop = std::max(0.0, arc.back() - step.lane->stop_back_m);
  double turned = heading_at(shape, arc, s_stop) - heading_at(shape, arc, std::max(0.0, s_stop - line_x));
  turned = std::atan2(std::sin(turned), std::cos(turned));
  LaneFit out = fit;
  out[2] = turned / (2.0 * std::max(line_x, 1.0));
  return out;
}

double Guide::transit_m(const GuideStep& step) {
  const Anchor a = anchor_of(*step.lane);
  const auto driven = turn_path(step, a.stop, a.yaw);
  if (!driven) return step.lane->stop_back_m + step.link->length;
  const auto& [points, end] = *driven;
  double along = 0.0;
  for (size_t i = 0; i < end; ++i)
    along += std::hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1]);
  const std::vector<Point2>& out = step.to_lane->shape;
  const double hx = out[1][0] - out[0][0], hy = out[1][1] - out[0][1];
  const double into = ((points[end][0] - out[0][0]) * hx + (points[end][1] - out[0][1]) * hy) / std::hypot(hx, hy);
  return along - into;  // less how far into the next lane the arc ends
}

std::optional<double> Guide::expected_line(double odometer, const std::optional<double>& last_line) const {
  const GuideStep* step = current();
  if (!step || step->lane->stop_back_m <= 0) return std::nullopt;
  const double to_line = step->lane->length - step->lane->stop_back_m;  // from the start of this lane
  const GuideStep* behind = previous();
  if (!behind) return base_ + to_line - start_offset_;
  if (!last_line) return std::nullopt;
  return *last_line + transit_m(*behind) + to_line;
}

std::optional<double> Guide::goal_position(const std::optional<double>& last_line) const {
  if (!arrived()) return std::nullopt;
  const GuideStep* behind = previous();
  if (!behind) return base_ + goal_offset_ - start_offset_;
  if (!last_line) return std::nullopt;
  return *last_line + transit_m(*behind) + goal_offset_;
}

std::optional<std::pair<std::vector<Point2>, size_t>> Guide::turn_path(const GuideStep& step, const Point2& stop,
                                                                       double yaw_map) {
  const MapLink& link = *step.link;
  const std::vector<Point2>& out_shape = step.to_lane->shape;
  if ((link.dir != "r" && link.dir != "l") || out_shape.size() < 2 || link.via.size() < 2) return std::nullopt;
  const double yaw_out = std::atan2(out_shape[1][1] - out_shape[0][1], out_shape[1][0] - out_shape[0][0]);
  const double turned = std::atan2(std::sin(yaw_out - yaw_map), std::cos(yaw_out - yaw_map));
  const double tightest = link.dir == "r" ? kRightTurnRadiusM : kTurnRadiusM;
  if (std::abs(turned) < kTurnMinAngle || (!link.far && link.length / std::abs(turned) >= tightest))
    return std::nullopt;
  const Point2 d1{std::cos(yaw_map), std::sin(yaw_map)}, d2{std::cos(yaw_out), std::sin(yaw_out)};
  const Point2& out0 = out_shape[0];
  const double cross = d1[0] * d2[1] - d1[1] * d2[0];
  const double ahead = ((out0[0] - stop[0]) * d2[1] - (out0[1] - stop[1]) * d2[0]) /
                       cross;  // from the stop point to the corner of the lanes
  const double radius = ahead > 0 ? std::min(tightest, ahead / std::tan(std::abs(turned) / 2)) : 0.0;
  if (radius < 3.0) return std::nullopt;
  const double tangent = radius * std::tan(std::abs(turned) / 2);
  const Point2 corner{stop[0] + ahead * d1[0], stop[1] + ahead * d1[1]};
  const Point2 start{corner[0] - tangent * d1[0], corner[1] - tangent * d1[1]};
  const double side = turned > 0 ? 1.0 : -1.0;  // the arc's centre is to the left of a left turn
  const Point2 centre{start[0] - side * radius * d1[1], start[1] + side * radius * d1[0]};
  const int steps = std::max(4, static_cast<int>(std::abs(turned) * radius / 1.0));
  std::vector<Point2> points{stop};
  Point2 end = start;
  for (int k = 0; k <= steps; ++k) {
    const double a = turned * k / steps;
    const double vx = start[0] - centre[0], vy = start[1] - centre[1];
    end = {centre[0] + vx * std::cos(a) - vy * std::sin(a), centre[1] + vx * std::sin(a) + vy * std::cos(a)};
    points.push_back(end);
  }
  for (const Point2& p : out_shape)
    if ((p[0] - end[0]) * d2[0] + (p[1] - end[1]) * d2[1] > 0)
      points.push_back(p);  // the lane after the junction, beyond the arc
  return std::make_pair(std::move(points), static_cast<size_t>(steps + 1));  // and the index of the arc's last point
}

std::pair<std::vector<Point2>, double> Guide::path(const GuideStep& step, double line_x, const LaneFit& fit_in) {
  const LaneFit fit = map_fit(step, line_x, fit_in);
  const std::vector<Point2>& shape = step.lane->shape;
  const auto [stop, yaw_map, beyond] = anchor_of(*step.lane);
  const double c0 = fit[0], c1 = fit[1], c2 = fit[2];
  const double y_stop = c0 + c1 * line_x + c2 * line_x * line_x;
  const double turn =
      std::atan(c1 + 2 * c2 * line_x) - yaw_map;  // how the map must be turned to lie on the car's measured lane
  const double cos_t = std::cos(turn), sin_t = std::sin(turn);
  std::vector<Point2> points{stop};
  if (auto driven =
          turn_path(step, stop,
                    yaw_map)) {  // a turn too tight for the car: an arc it can steer, on to the lane after the junction
    points = std::move(driven->first);
  } else {
    for (size_t i = beyond; i < shape.size(); ++i) points.push_back(shape[i]);
    for (const Point2& p : step.link->via) points.push_back(p);
    const std::vector<Point2>& follow = step.to_lane->shape;
    double travelled = 0;
    for (size_t i = 0; i + 1 < follow.size(); ++i) {
      points.push_back(follow[i + 1]);
      travelled += std::hypot(follow[i + 1][0] - follow[i][0], follow[i + 1][1] - follow[i][1]);
      if (travelled >= kFollowM) break;
    }
  }
  std::vector<Point2> out;
  for (int x = 0; x < static_cast<int>(line_x); ++x)
    out.push_back({static_cast<double>(x), c0 + c1 * x + c2 * x * x});  // the car's own lane
  for (const Point2& p : points) {
    const double qx = p[0] - stop[0], qy = p[1] - stop[1];
    const Point2 car{line_x + cos_t * qx - sin_t * qy, y_stop + sin_t * qx + cos_t * qy};
    if (out.empty() || std::hypot(car[0] - out.back()[0], car[1] - out.back()[1]) > 0.05) out.push_back(car);
  }
  return {out, step.to_lane->width / 2};
}

}  // namespace parallax
