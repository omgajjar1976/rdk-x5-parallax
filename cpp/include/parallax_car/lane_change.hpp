// Changing lanes on a road, to be in the lane a turn needs (the route says where). The car follows a held path like the one through a
// junction (junction.hpp), an S from its lane's line to the next lane's, made from the lane the camera measures. A side LiDAR says whether
// the next lane is free beside and behind the car: without one the car never changes lanes. No ROS. In C++ only: the Python reference plans the
// route with its lane changes but does not drive them.
#pragma once

#include <vector>

#include "parallax_car/lidar_geom.hpp"
#include "parallax_car/route_map.hpp"

namespace parallax {

constexpr double kChangeLenM = 20.0;     // the S takes this much road (a lateral acceleration of about 1 m/s^2 at 3.5 m/s)
constexpr double kChangeSettleM = 4.0;   // then the path goes straight on this far before the camera's lane is taken again
constexpr double kChangeSpeedMps = 3.5;  // the most the car drives while it changes lanes
constexpr double kChangeWaitMps = 2.0;   // while waiting for the next lane to be free: slowly, to keep the road for the change
constexpr double kChangeAbortM = 26.0;   // too little road left (before the stop line) to start: the route is planned again to keep the lane
// kChangeRoomM (route_map.hpp): the road needed ahead to start one when planning

constexpr double kSideBackM = 30.0;   // the next lane is looked at from this far behind the rear axle ...
constexpr double kSideFrontM = 22.0;  // ... to this far ahead of it (as far as the S takes the car: it must not end on a car's tail)
constexpr double kSideHalfM = 2.2;    // and this far to each side of that lane's middle
constexpr int kSideClearScans = 15;   // scans in a row (1.5 s) that must show it free: a car coming up from behind is seen well before it is beside us
constexpr int kSideMinPoints = 3;     // returns of a vehicle in the box

// True if something solid stands in the next lane beside or behind the car. side: +1 the lane to the left, -1 to the right;
// lane_width: the distance between the lanes' middles. Points are in the car frame (x forward from the rear axle, y left).
bool side_blocked(const std::vector<Point>& points, int side, double lane_width);

// The S, in the car frame: `fit` is the lane the car is in (c0, c1, c2 as the camera measures), the car goes `side` lane_width to the left
// (+1) or right (-1) over kChangeLenM, then straight on. A point every metre, from behind the car to well past the end.
Path change_path(const LaneFit& fit, int side, double lane_width);

}  // namespace parallax
