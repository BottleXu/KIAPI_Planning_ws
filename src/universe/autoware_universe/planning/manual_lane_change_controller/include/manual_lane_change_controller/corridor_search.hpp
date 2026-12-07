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
#include <optional>
#include <unordered_set>
#include <vector>

namespace manual_lane_change_controller
{

/// Fixed circular order for first-intersection branch selection.
enum class BranchKind { Left = 0, Straight = 1, Right = 2, UTurn = 3 };

struct IntersectionBranch
{
  BranchKind kind{BranchKind::Straight};
  lanelet::Id exit_lanelet_id{0};
  bool available{false};
};

struct CorridorSearchParams
{
  double forward_length{450.0};
  size_t max_path_candidates{256};
  /// When set, candidates that pass through this first-intersection branch are preferred.
  std::optional<BranchKind> preferred_branch{};
};

/// One longitudinal step of the corridor. `lateral_from` holds the lanelets the corridor left by
/// a lane change inside this step (they stay in the segment so the route area covers them).
struct CorridorStep
{
  lanelet::ConstLanelet preferred;
  std::vector<lanelet::ConstLanelet> lateral_from;
};

/// Fixed 4-slot circular list (Left, Straight, Right, UTurn). Missing exits are `available=false`.
std::vector<IntersectionBranch> list_first_intersection_branches(
  const autoware::route_handler::RouteHandler & route_handler, const lanelet::ConstLanelet & start,
  const double max_search_length = 450.0);

const char * branch_kind_to_string(BranchKind kind);

/// Search a corridor of `params.forward_length` ahead of `ego_pose`, starting at `start`.
/// Ranking: reaches length, preferred first-intersection branch (if set), fewer extra turns
/// after that junction (later intersections stay Straight), route overlap, fewer lane changes,
/// smaller heading change.
std::vector<CorridorStep> search_corridor(
  const autoware::route_handler::RouteHandler & route_handler, const lanelet::ConstLanelet & start,
  const geometry_msgs::msg::Pose & ego_pose, const std::unordered_set<int64_t> & route_lanelet_ids,
  const CorridorSearchParams & params);

geometry_msgs::msg::Pose lanelet_end_pose(const lanelet::ConstLanelet & lanelet);

}  // namespace manual_lane_change_controller

#endif  // MANUAL_LANE_CHANGE_CONTROLLER__CORRIDOR_SEARCH_HPP_
