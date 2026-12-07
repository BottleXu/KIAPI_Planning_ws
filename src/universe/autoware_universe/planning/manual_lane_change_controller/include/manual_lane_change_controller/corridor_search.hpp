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

#ifndef MANUAL_LANE_CHANGE_CONTROLLER__CORRIDOR_SEARCH_HPP_
#define MANUAL_LANE_CHANGE_CONTROLLER__CORRIDOR_SEARCH_HPP_

#include <autoware/route_handler/route_handler.hpp>

#include <geometry_msgs/msg/pose.hpp>

#include <lanelet2_core/primitives/Lanelet.h>

#include <cstdint>
#include <unordered_set>
#include <vector>

namespace manual_lane_change_controller
{

struct CorridorSearchParams
{
  double forward_length{450.0};
  size_t max_path_candidates{256};
};

/// One longitudinal step of the corridor. `lateral_from` holds the lanelets the corridor left by
/// a lane change inside this step (they stay in the segment so the route area covers them).
struct CorridorStep
{
  lanelet::ConstLanelet preferred;
  std::vector<lanelet::ConstLanelet> lateral_from;
};

/// Search a corridor of `params.forward_length` ahead of `ego_pose`, starting at `start`.
/// Candidates come from RoutingGraph::possiblePaths (first without lane changes, then with lane
/// changes when no candidate reaches the length) and are ranked by: reaches the length, overlap
/// with `route_lanelet_ids`, fewer turning lanelets, fewer lane changes, smaller heading change.
/// Returns an empty vector when fewer than two steps are found.
std::vector<CorridorStep> search_corridor(
  const autoware::route_handler::RouteHandler & route_handler, const lanelet::ConstLanelet & start,
  const geometry_msgs::msg::Pose & ego_pose, const std::unordered_set<int64_t> & route_lanelet_ids,
  const CorridorSearchParams & params);

/// Pose at the end of the lanelet centerline, oriented along its last segment.
geometry_msgs::msg::Pose lanelet_end_pose(const lanelet::ConstLanelet & lanelet);

}  // namespace manual_lane_change_controller

#endif  // MANUAL_LANE_CHANGE_CONTROLLER__CORRIDOR_SEARCH_HPP_
