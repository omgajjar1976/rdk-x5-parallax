#include "parallax_car/signal_map.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

#include "parallax_car/car.hpp"

namespace parallax {

namespace {
constexpr double kHeadW = 0.3, kHeadH = 0.8;  // a head: three lamps in a column
constexpr double kRadiusPx = 90;  // a detection further than this from the nearest head is not ours, and nearer than
                                  // this by the head's own size:
constexpr double kRadiusMinPx = 20,
                 kReachHeads = 2.0;  // a pose error of 1 m moves a head by about 1.25 of its own heights
constexpr double kTinyShare = 0.25;  // see signal_map.py
}  // namespace

std::vector<MapHead> parse_map_heads(const std::string& text) {
  std::vector<MapHead> out;
  if (text.empty() || text == "none") return out;
  std::string list = text;
  std::replace(list.begin(), list.end(), '/', ';');  // '/' survives the shell, ';' does not
  std::stringstream parts(list);
  std::string part;
  while (std::getline(parts, part, ';')) {
    for (char& c : part)
      if (c == ',') c = ' ';
    std::stringstream values(part);
    MapHead head{};
    if (!(values >> head.ahead >> head.left >> head.height)) continue;
    double mine = 1;
    if (values >> mine) head.mine = mine != 0;
    out.push_back(head);
  }
  return out;
}

std::vector<ExpectedHead> expected_heads(const std::vector<MapHead>& heads, double line_x, const LaneFit& fit,
                                         double fx, double fy, double cx, double cy) {
  const double yaw = std::atan(fit[1] + 2 * fit[2] * line_x);
  const double line_y = fit[0] + fit[1] * line_x + fit[2] * line_x * line_x;
  std::vector<ExpectedHead> out;
  for (const MapHead& h : heads) {
    const double x = line_x + h.ahead * std::cos(yaw) - h.left * std::sin(yaw);
    const double y = line_y + h.ahead * std::sin(yaw) + h.left * std::cos(yaw);
    const double z = x - car::kCamForwardM;
    if (z < 1.0) continue;  // beside or behind the camera
    out.push_back({cx - fx * (y - car::kCamLeftM) / z, cy - fy * (h.height - car::kCamHeightM) / z, fx * kHeadW / z,
                   fy * kHeadH / z, h.mine});
  }
  return out;
}

int heads_of_ours(const std::vector<Head>& detected, const std::vector<ExpectedHead>& wanted) {
  std::set<int> colours;
  for (const Head& d : detected) {
    const double u = d.box[0] + d.box[2] / 2.0, v = d.box[1] + d.box[3] / 2.0;
    const ExpectedHead* nearest = nullptr;
    double best = 1e18;
    for (const ExpectedHead& e : wanted) {
      const double dist = std::hypot(u - e.u, v - e.v);
      if (dist < best) {
        best = dist;
        nearest = &e;
      }
    }
    if (!nearest || !nearest->mine || !d.colour) continue;
    const double size = std::max(nearest->w, nearest->h);
    // a blob far smaller than the head is a far lamp unless it lies on it
    const double reach = std::max(d.box[2], d.box[3]) < kTinyShare * size ? 1.0 : kReachHeads;
    if (best <= std::min(kRadiusPx, std::max(kRadiusMinPx, reach * size))) colours.insert(d.colour);
  }
  return colours.size() == 1 ? *colours.begin() : 0;
}

}  // namespace parallax
