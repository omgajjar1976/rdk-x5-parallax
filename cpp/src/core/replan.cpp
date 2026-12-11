#include "parallax_car/replan.hpp"

#include <algorithm>

namespace parallax {

std::optional<std::pair<const MapLane*, double>> map_position(const Guide& guide, double odometer,
                                                              const std::optional<double>& last_line) {
  const GuideStep* behind = guide.previous();
  if (!behind) return std::make_pair(guide.route().lanes.front(), guide.start_offset() + odometer - guide.base());
  if (!last_line) return std::nullopt;
  return std::make_pair(behind->to_lane, std::max(odometer - *last_line - Guide::transit_m(*behind), 0.0));
}

Replanned replan(const RouteMap& map, const Guide& guide, double odometer, const std::optional<double>& last_line,
                 const std::pair<std::string, double>& goal, const RouteConditions& now, std::optional<Guide>& out,
                 bool allow_change, bool force) {
  const auto here = map_position(guide, odometer, last_line);
  if (!here) return Replanned::kLater;
  const auto [lane, offset] = *here;
  if (lane->stop_back_m > 0 && guide.current() && lane->length - lane->stop_back_m - offset < kDecideBeforeM)
    return Replanned::kLater;
  RouteConditions conditions = now;
  conditions.keep_lane = !allow_change;
  conditions.no_uturn = true;
  const auto found = map.route(lane->id, offset, goal.first, goal.second, conditions);
  if (!found) return Replanned::kNoRoute;
  if (goal == guide.goal() && !force) {
    const Route& old = guide.route();
    const size_t from = std::find(old.lanes.begin(), old.lanes.end(), lane) - old.lanes.begin();
    Route rest;
    rest.lanes.assign(old.lanes.begin() + from, old.lanes.end());
    rest.links.assign(old.links.begin() + from, old.links.end());
    if (rest.lanes == found->lanes) return Replanned::kKeep;
    if (map.drive_time(rest, offset, goal.second, now) - found->cost_s < kSwitchGainS) return Replanned::kKeep;
  }
  out.emplace(*found, offset, goal.second, odometer);
  return Replanned::kNew;
}

}  // namespace parallax
