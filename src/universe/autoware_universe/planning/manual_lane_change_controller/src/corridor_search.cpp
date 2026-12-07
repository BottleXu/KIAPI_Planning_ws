// Copyright 2026 Autoware Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "manual_lane_change_controller/corridor_search.hpp"

#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_set>
#include <vector>

namespace manual_lane_change_controller
{
namespace
{
struct Candidate
{
  lanelet::ConstLanelets lanelets;
  double length{0.0};
  bool reached{false};
  size_t route_overlap{0};
  size_t turns{0};
  size_t lane_changes{0};
  double heading_change{0.0};
};

double normalize_angle(const double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double centerline_yaw(const lanelet::ConstLanelet & lanelet, const bool at_end)
{
  const auto centerline = lanelet.centerline2d();
  if (centerline.size() < 2) {
    return 0.0;
  }
  const auto & p0 = at_end ? centerline[centerline.size() - 2] : centerline[0];
  const auto & p1 = at_end ? centerline[centerline.size() - 1] : centerline[1];
  return std::atan2(p1.y() - p0.y(), p1.x() - p0.x());
}

bool is_turn_lanelet(const lanelet::ConstLanelet & lanelet)
{
  const std::string turn_direction = lanelet.attributeOr("turn_direction", "none");
  return turn_direction == "left" || turn_direction == "right";
}

bool is_lateral_neighbor(
  const autoware::route_handler::RouteHandler & route_handler, const lanelet::ConstLanelet & from,
  const lanelet::ConstLanelet & to)
{
  const auto left = route_handler.getLeftLanelet(from, true, true);
  if (left && left->id() == to.id()) {
    return true;
  }
  const auto right = route_handler.getRightLanelet(from, true, true);
  return right && right->id() == to.id();
}

Candidate evaluate(
  const autoware::route_handler::RouteHandler & route_handler, const lanelet::ConstLanelets & path,
  const double ego_offset, const std::unordered_set<int64_t> & route_lanelet_ids,
  const double forward_length)
{
  Candidate candidate;
  std::unordered_set<int64_t> visited;
  for (const auto & lanelet : path) {
    if (!visited.insert(lanelet.id()).second) {
      break;  // circular road
    }
    const double lanelet_length = static_cast<double>(lanelet::geometry::length2d(lanelet));
    if (candidate.lanelets.empty()) {
      candidate.length = lanelet_length - ego_offset;
    } else {
      const auto & prev = candidate.lanelets.back();
      if (is_lateral_neighbor(route_handler, prev, lanelet)) {
        // A lane change keeps the longitudinal position, so swap the lanelet length.
        candidate.length +=
          lanelet_length - static_cast<double>(lanelet::geometry::length2d(prev));
        ++candidate.lane_changes;
      } else {
        candidate.length += lanelet_length;
        candidate.heading_change += std::abs(
          normalize_angle(centerline_yaw(lanelet, false) - centerline_yaw(prev, true)));
      }
    }
    if (route_lanelet_ids.count(lanelet.id()) != 0) {
      ++candidate.route_overlap;
    }
    if (is_turn_lanelet(lanelet)) {
      ++candidate.turns;
    }
    candidate.lanelets.push_back(lanelet);
  }
  candidate.reached = candidate.length >= forward_length;
  return candidate;
}

bool is_better(const Candidate & a, const Candidate & b)
{
  if (a.reached != b.reached) {
    return a.reached;
  }
  if (!a.reached && std::abs(a.length - b.length) > 1e-3) {
    return a.length > b.length;
  }
  return std::make_tuple(
           -static_cast<int64_t>(a.route_overlap), a.turns, a.lane_changes, a.heading_change) <
         std::make_tuple(
           -static_cast<int64_t>(b.route_overlap), b.turns, b.lane_changes, b.heading_change);
}

std::optional<Candidate> find_best_candidate(
  const autoware::route_handler::RouteHandler & route_handler, const lanelet::ConstLanelet & start,
  const double ego_offset, const std::unordered_set<int64_t> & route_lanelet_ids,
  const CorridorSearchParams & params, const bool include_lane_changes)
{
  const auto routing_graph = route_handler.getRoutingGraphPtr();
  if (!routing_graph) {
    return std::nullopt;
  }

  lanelet::routing::PossiblePathsParams possible_paths_params;
  possible_paths_params.routingCostLimit = params.forward_length + ego_offset;
  possible_paths_params.routingCostId = 0;
  possible_paths_params.includeLaneChanges = include_lane_changes;
  possible_paths_params.includeShorterPaths = true;
  const auto paths = routing_graph->possiblePaths(start, possible_paths_params);

  std::optional<Candidate> best;
  size_t evaluated = 0;
  for (const auto & path : paths) {
    if (evaluated++ >= params.max_path_candidates) {
      break;
    }
    lanelet::ConstLanelets lanelets(path.begin(), path.end());
    auto candidate =
      evaluate(route_handler, lanelets, ego_offset, route_lanelet_ids, params.forward_length);
    if (!best || is_better(candidate, *best)) {
      best = std::move(candidate);
    }
  }
  return best;
}

std::vector<CorridorStep> to_steps(
  const autoware::route_handler::RouteHandler & route_handler,
  const lanelet::ConstLanelets & lanelets)
{
  std::vector<CorridorStep> steps;
  for (const auto & lanelet : lanelets) {
    if (!steps.empty() && is_lateral_neighbor(route_handler, steps.back().preferred, lanelet)) {
      steps.back().lateral_from.push_back(steps.back().preferred);
      steps.back().preferred = lanelet;
      continue;
    }
    steps.push_back(CorridorStep{lanelet, {}});
  }
  return steps;
}
}  // namespace

std::vector<CorridorStep> search_corridor(
  const autoware::route_handler::RouteHandler & route_handler, const lanelet::ConstLanelet & start,
  const geometry_msgs::msg::Pose & ego_pose, const std::unordered_set<int64_t> & route_lanelet_ids,
  const CorridorSearchParams & params)
{
  const lanelet::BasicPoint2d ego_point(ego_pose.position.x, ego_pose.position.y);
  const double ego_offset = std::clamp(
    lanelet::geometry::toArcCoordinates(start.centerline2d(), ego_point).length, 0.0,
    static_cast<double>(lanelet::geometry::length2d(start)));

  const auto without_lane_change =
    find_best_candidate(route_handler, start, ego_offset, route_lanelet_ids, params, false);
  std::optional<Candidate> best = without_lane_change;
  if (!best || !best->reached) {
    const auto with_lane_change =
      find_best_candidate(route_handler, start, ego_offset, route_lanelet_ids, params, true);
    if (with_lane_change && (!best || is_better(*with_lane_change, *best))) {
      best = with_lane_change;
    }
  }
  if (!best) {
    return {};
  }

  auto steps = to_steps(route_handler, best->lanelets);
  if (steps.size() < 2) {
    return {};
  }
  return steps;
}

geometry_msgs::msg::Pose lanelet_end_pose(const lanelet::ConstLanelet & lanelet)
{
  geometry_msgs::msg::Pose pose;
  const auto centerline = lanelet.centerline();
  if (centerline.empty()) {
    pose.orientation.w = 1.0;
    return pose;
  }
  const auto & end = centerline.back();
  pose.position.x = end.x();
  pose.position.y = end.y();
  pose.position.z = end.z();

  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, centerline_yaw(lanelet, true));
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  pose.orientation.w = quaternion.w();
  return pose;
}

}  // namespace manual_lane_change_controller
