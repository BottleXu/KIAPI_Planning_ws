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

#ifndef GOAL_GUARD_NODE_HPP_
#define GOAL_GUARD_NODE_HPP_

#include <autoware/route_handler/route_handler.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/route_state.hpp>

#include <optional>

namespace manual_lane_change_controller
{

/// Relays the mission route to the behavior planner. When the route corridor has been extended
/// past the mission goal (manual lane change), the relayed goal_pose is moved to the end of the
/// corridor so that the behavior planner does not stop at the original goal. The mission route
/// itself (and therefore RViz / arrival checking) keeps the original goal.
class GoalGuardNode : public rclcpp::Node
{
public:
  explicit GoalGuardNode(const rclcpp::NodeOptions & options);

private:
  void on_map(const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg);
  void on_route(const autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr msg);
  /// Relays an empty route when the mission route is cleared so that the behavior planner stops
  /// planning toward the previous goal.
  void on_route_state(const autoware_planning_msgs::msg::RouteState::ConstSharedPtr msg);
  void publish_route();

  /// Goal pose to relay, or nullopt when the route must be passed through unchanged.
  std::optional<geometry_msgs::msg::Pose> compute_guarded_goal(
    const autoware_planning_msgs::msg::LaneletRoute & route) const;

  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr sub_map_;
  rclcpp::Subscription<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr sub_route_;
  rclcpp::Subscription<autoware_planning_msgs::msg::RouteState>::SharedPtr sub_route_state_;
  rclcpp::Publisher<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr pub_route_;

  autoware::route_handler::RouteHandler route_handler_;
  autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr last_route_;
  bool enable_{true};
};

}  // namespace manual_lane_change_controller

#endif  // GOAL_GUARD_NODE_HPP_
