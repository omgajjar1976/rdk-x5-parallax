// Which traffic light heads are OURS: the map lists the heads of the approach (where they stand relative to the stop
// line), the car works out where each must appear in the picture and reads only the detections there. No ROS. Same as
// src/signal_map.py.
#pragma once

#include <string>
#include <vector>

#include "parallax_car/junction_vision.hpp"
#include "parallax_car/lane_geom.hpp"

namespace parallax {

// metres: past the stop line, left of the lane the route uses (right is negative), height above the road
struct MapHead {
  double ahead, left, height;
  bool mine = true;  // a head of the route's approach (false: another approach's)
};
// where a map head must appear: centre and size in image pixels
struct ExpectedHead {
  double u, v, w, h;
  bool mine;
};

// "ahead,left,height[,mine]/ahead,left,height[,mine]/..." (';' also separates); empty or "none" gives nothing.
std::vector<MapHead> parse_map_heads(const std::string& text);
// line_x: the stop line ahead of the rear axle (m); fit: the lane the car stands in.
std::vector<ExpectedHead> expected_heads(const std::vector<MapHead>& heads, double line_x, const LaneFit& fit,
                                         double fx, double fy, double cx, double cy);
// The colour the detections that belong to our heads agree on (a detection belongs to the nearest map head in the
// picture, within 90 px, if that is one of ours); 0 if none is readable or they disagree.
int heads_of_ours(const std::vector<Head>& detected, const std::vector<ExpectedHead>& wanted);

}  // namespace parallax
