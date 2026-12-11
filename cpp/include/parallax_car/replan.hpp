// Replanning while driving (see src/replan.py). Where the car is comes from its route and odometer; a new route starts
// there and is taken only if the car can: no lane change, no u-turn, decided well before the next junction. No ROS.
#pragma once

#include <optional>
#include <string>
#include <utility>

#include "parallax_car/guidance.hpp"

namespace parallax {

constexpr double kDecideBeforeM = 20.0;  // a new route is chosen this far before the next junction's line at the latest
constexpr double kSwitchGainS = 10.0;    // for the same destination, change route only for at least this much

enum class Replanned { kKeep, kNew, kLater, kNoRoute };

// (lane, metres along it) of the car's rear axle, or nothing without a line behind to measure from.
std::optional<std::pair<const MapLane*, double>> map_position(const Guide& guide, double odometer,
                                                              const std::optional<double>& last_line);

// goal: (road, metres along it). Sets `out` when the answer is kNew. allow_change: the car can change lanes (the route may
// have a lane change on a road with room for it; never a u-turn); else it keeps its lane. force: take the new route even
// if the old one is nearly as good (the old one cannot be driven).
Replanned replan(const RouteMap& map, const Guide& guide, double odometer, const std::optional<double>& last_line,
                 const std::pair<std::string, double>& goal, const RouteConditions& now, std::optional<Guide>& out,
                 bool allow_change = false, bool force = false);

}  // namespace parallax
