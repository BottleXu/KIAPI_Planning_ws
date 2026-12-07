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

#include "goal_guard_node.hpp"

#include "manual_lane_change_controller/corridor_search.hpp"

#include <lanelet2_core/geometry/Lanelet.h>

#include <memory>

namespace manual_lane_change_controller
{

GoalGuardNode::GoalGuardNode(const rclcpp::NodeOptions & options)
: Node("goal_guard", options)
{
  enable_ = declare_parameter<bool>("enable");

  const auto latched_qos = rclcpp::QoS(1).transient_local();
  pub_route_ =
    create_publisher<autoware_planning_msgs::msg::LaneletRoute>("~/output/route", latched_qos);
  sub_map_ = create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
    "~/input/vector_map", rclcpp::QoS(1).transient_local(),
    std::bind(&GoalGuardNode::on_map, this, std::placeholders::_1));
  sub_route_ = create_subscription<autoware_planning_msgs::msg::LaneletRoute>(
    "~/input/route", latched_qos, std::bind(&GoalGuardNode::on_route, this, std::placeholders::_1));
  sub_route_state_ = create_subscription<autoware_planning_msgs::msg::RouteState>(
    "~/input/route_state", latched_qos,
    std::bind(&GoalGuardNode::on_route_state, this, std::placeholders::_1));
}

void GoalGuardNode::on_map(const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg)
{
  route_handler_.setMap(*msg);
  // A route received before the map was passed through; re-evaluate it now.
  if (last_route_) {
    publish_route();
  }
}

void GoalGuardNode::on_route(const autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr msg)
{
  last_route_ = msg;
  publish_route();
}

void GoalGuardNode::on_route_state(
  const autoware_planning_msgs::msg::RouteState::ConstSharedPtr msg)
{
  if (msg->state != autoware_planning_msgs::msg::RouteState::UNSET || !last_route_) {
    return;
  }
  last_route_ = nullptr;
  autoware_planning_msgs::msg::LaneletRoute empty_route;
  empty_route.header.stamp = msg->stamp;
  empty_route.header.frame_id = "map";
  pub_route_->publish(empty_route);
  RCLCPP_INFO(get_logger(), "Mission route cleared: relaying an empty route.");
}

void GoalGuardNode::publish_route()
{
  const auto guarded_goal = compute_guarded_goal(*last_route_);
  if (!guarded_goal) {
    pub_route_->publish(*last_route_);
    return;
  }

  auto route = *last_route_;
  route.goal_pose = *guarded_goal;
  RCLCPP_INFO(
    get_logger(),
    "Route corridor extends past the mission goal: relaying goal (%.2f, %.2f) -> corridor end "
    "(%.2f, %.2f).",
    last_route_->goal_pose.position.x, last_route_->goal_pose.position.y,
    route.goal_pose.position.x, route.goal_pose.position.y);
  pub_route_->publish(route);
}

std::optional<geometry_msgs::msg::Pose> GoalGuardNode::compute_guarded_goal(
  const autoware_planning_msgs::msg::LaneletRoute & route) const
{
  if (!enable_ || route.segments.empty() || !route_handler_.isMapMsgReady()) {
    return std::nullopt;
  }
  const auto map = route_handler_.getLaneletMapPtr();
  const auto & last_segment = route.segments.back();
  if (
    last_segment.preferred_primitive.primitive_type == "area" ||
    !map->laneletLayer.exists(last_segment.preferred_primitive.id)) {
    return std::nullopt;
  }

  const lanelet::BasicPoint2d goal_point(route.goal_pose.position.x, route.goal_pose.position.y);
  for (const auto & primitive : last_segment.primitives) {
    if (primitive.primitive_type == "area" || !map->laneletLayer.exists(primitive.id)) {
      continue;
    }
    if (lanelet::geometry::inside(map->laneletLayer.get(primitive.id), goal_point)) {
      return std::nullopt;
    }
  }

  return lanelet_end_pose(map->laneletLayer.get(last_segment.preferred_primitive.id));
}

}  // namespace manual_lane_change_controller

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(manual_lane_change_controller::GoalGuardNode)
