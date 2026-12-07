// Copyright 2025 Autoware Foundation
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

#ifndef MANUAL_LANE_CHANGE_HANDLER_HPP_
#define MANUAL_LANE_CHANGE_HANDLER_HPP_

#include <autoware/mission_planner_universe/service_utils.hpp>
#include <autoware/route_handler/route_handler.hpp>
#include <autoware_lanelet2_extension/utility/query.hpp>
#include <autoware_lanelet2_extension/utility/utilities.hpp>
#include <autoware_utils/ros/polling_subscriber.hpp>
#include <manual_lane_change_controller/corridor_search.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <autoware_internal_debug_msgs/msg/int32_stamped.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <autoware_planner_selector/srv/select_planner.hpp>
#include <autoware_planning_msgs/msg/lanelet_primitive.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/lanelet_segment.hpp>
#include <autoware_planning_msgs/srv/set_lanelet_route.hpp>
#include <autoware_planning_msgs/srv/set_preferred_primitive.hpp>
#include <autoware_planning_msgs/srv/set_waypoint_route.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tier4_external_api_msgs/srv/set_preferred_lane.hpp>
#include <tier4_external_api_msgs/srv/set_turn_preference.hpp>
#include <tier4_planning_msgs/msg/reroute_availability.hpp>

#include <boost/uuid/uuid.hpp>
#include <boost/uuid/uuid_generators.hpp>

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace autoware::manual_lane_change_handler
{

using autoware_planning_msgs::msg::LaneletPrimitive;
using autoware_planning_msgs::msg::LaneletRoute;
using autoware_planning_msgs::msg::LaneletSegment;
using autoware_planning_msgs::srv::SetPreferredPrimitive;
using tier4_external_api_msgs::srv::SetPreferredLane;
using tier4_external_api_msgs::srv::SetTurnPreference;
using manual_lane_change_controller::BranchKind;

struct LaneChangeRequestResult
{
  std::vector<LaneletPrimitive> preferred_primitives;
  std::vector<LaneletSegment> segments;
  bool success;
  std::string message;
};

enum class DIRECTION {
  MANUAL_LEFT,
  MANUAL_RIGHT,
  AUTO,
};

class ManualLaneChangeHandler : public rclcpp::Node
{
public:
  explicit ManualLaneChangeHandler(const rclcpp::NodeOptions & options);

  void publish_processing_time(autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch)
  {
    autoware_internal_debug_msgs::msg::Float64Stamped processing_time_msg;
    processing_time_msg.stamp = get_clock()->now();
    processing_time_msg.data = stop_watch.toc();
    pub_processing_time_->publish(processing_time_msg);
  }

private:
  std::vector<autoware_planning_msgs::msg::LaneletPrimitive> sort_primitives_left_to_right(
    const autoware::route_handler::RouteHandler & route_handler,
    autoware_planning_msgs::msg::LaneletPrimitive preferred_primitive,
    std::vector<autoware_planning_msgs::msg::LaneletPrimitive> primitives);

  /// Add left/right map neighbors into the segment so preferred can leave the original route
  /// corridor (updates the route area after the mission planner applies the segments).
  size_t expand_segment_with_adjacent_lanes(LaneletSegment & segment);

  /// Expand segments[from..] with adjacent lanes without listing a lanelet in two segments.
  void expand_segments_unique(std::vector<LaneletSegment> & segments, const size_t from);

  /// isRouteLooped with the duplicated lanelet logged.
  bool is_looped_with_log(const std::vector<LaneletSegment> & segments) const;

  /// Rebuild mission segments from map ego forward (near/past goal, outside route area).
  /// Extends the corridor only: route.goal_pose stays the user-set mission goal so that
  /// echo_back_goal_pose and arrival_checker keep agreeing with it.
  /// Returns the new segment count (0 on failure).
  size_t rebuild_route_corridor_from_ego(
    LaneletRoute & route, const int64_t ego_lanelet_id, const double forward_length_override = 0.0);

  /// After a corridor rebuild, re-apply accumulated manual LEFT/RIGHT shifts to preferreds.
  bool apply_shift_number_to_route(LaneletRoute & route);

  /// When near/past the mission goal during a manual LEFT/RIGHT override, extend the route
  /// corridor so the trajectory horizon survives. Called from odometry (throttled).
  void maybe_refresh_route_corridor_for_goal();

  /// True if ego is inside the original 2D-Goal route corridor (baseline_route_).
  bool is_ego_inside_baseline_route() const;

  /// True if ego is ahead of the original goal along the original preferred lanelets.
  bool is_ego_past_baseline_goal() const;

  /// AUTO outside the original route: plan a new route to the original goal (new UUID).
  /// Returns {accepted, message}; the result of the reroute itself is only logged.
  std::pair<bool, std::string> request_reroute_to_original_goal();

  /// Dual planner: request the behavior stack so the lane change path is actually selected.
  void request_behavior_planner_for_lane_change();
  void request_planner_selection(const std::string & planner);

  bool lanelet_exists(const int64_t id) const
  {
    return route_handler_.getLaneletMapPtr() &&
           route_handler_.getLaneletMapPtr()->laneletLayer.exists(id);
  }

  lanelet::ConstLanelet get_lanelet_by_id(const int64_t id) const
  {
    return route_handler_.getLaneletMapPtr()->laneletLayer.get(id);
  }

  void route_callback(const LaneletRoute::ConstSharedPtr msg);
  void set_preferred_lane(
    const SetPreferredLane::Request::SharedPtr req,
    const SetPreferredLane::Response::SharedPtr res);
  void set_turn_preference(
    const SetTurnPreference::Request::SharedPtr req,
    const SetTurnPreference::Response::SharedPtr res);
  LaneChangeRequestResult process_lane_change_request(
    const int64_t ego_lanelet_id, const SetPreferredLane::Request::SharedPtr req);
  void publish_shift_number();
  void clear_turn_preference();
  void maybe_clear_turn_preference_after_exit();
  std::optional<int64_t> resolve_ego_lanelet_id() const;
  bool is_turn_preference_active() const;
  /// True while corridor/DA extension should continue (until AUTO).
  bool should_keep_corridor_extension() const;
  double compute_corridor_extension_ratio() const;
  bool route_contains_lanelet_id(const LaneletRoute & route, const int64_t lanelet_id) const;

  rclcpp::Service<SetPreferredLane>::SharedPtr srv_set_preferred_lane;
  rclcpp::Service<SetTurnPreference>::SharedPtr srv_set_turn_preference_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;
  rclcpp::Subscription<autoware_map_msgs::msg::LaneletMapBin>::SharedPtr sub_map_;
  rclcpp::Subscription<LaneletRoute>::SharedPtr sub_route_;
  autoware_utils::InterProcessPollingSubscriber<tier4_planning_msgs::msg::RerouteAvailability>
    sub_reroute_availability_{this, "~/input/reroute_availability"};
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Float64Stamped>::SharedPtr
    pub_processing_time_;
  rclcpp::Publisher<autoware_internal_debug_msgs::msg::Int32Stamped>::SharedPtr pub_shift_number_;

  autoware::route_handler::RouteHandler route_handler_;

  nav_msgs::msg::Odometry::ConstSharedPtr odometry_;
  std::shared_ptr<LaneletRoute> current_route_;
  /// Original 2D-Goal route (not updated on same-UUID corridor rebuild).
  std::shared_ptr<LaneletRoute> baseline_route_;
  rclcpp::Client<autoware_planning_msgs::srv::SetPreferredPrimitive>::SharedPtr client_;
  rclcpp::Client<autoware_planner_selector::srv::SelectPlanner>::SharedPtr select_planner_client_;
  rclcpp::Client<autoware_planning_msgs::srv::SetWaypointRoute>::SharedPtr reroute_client_;
  std::string reroute_service_name_;
  rclcpp::Logger logger_;

  int8_t shift_number_{0};
  BranchKind current_branch_kind_{BranchKind::Straight};
  int64_t pending_exit_lanelet_id_{0};
  bool turn_preference_engaged_{false};
  /// Keep extending the route corridor/DA after a turn until AUTO is pressed.
  bool keep_corridor_extension_until_auto_{false};
  bool corridor_refresh_in_flight_{false};
  bool check_reroute_availability_{false};
  bool force_behavior_planner_on_lane_change_{false};
  std::string select_planner_service_name_;
  double corridor_forward_length_{450.0};
  double corridor_refresh_margin_{200.0};
  int64_t corridor_refresh_interval_ns_{2'000'000'000LL};
  size_t corridor_max_path_candidates_{256};
  double corridor_velocity_ref_{10.0};
  double corridor_velocity_extension_gain_{1.0};
  double corridor_extension_ratio_min_{1.0};
  double corridor_extension_ratio_max_{2.0};
  bool turn_return_enable_{true};
  bool turn_return_reject_when_next_is_turn_{true};
  double turn_return_min_distance_to_turn_{50.0};
  double turn_return_min_return_length_{30.0};
  // Nanoseconds instead of rclcpp::Time: the member and get_clock() can disagree on time
  // source (sim vs system), and subtracting those throws in the odometry callback.
  int64_t last_corridor_refresh_attempt_ns_{0};
  /// After AUTO restore, skip proactive corridor extension until the next LEFT/RIGHT.
  bool suppress_proactive_corridor_after_auto_{false};
};

}  // namespace autoware::manual_lane_change_handler

#endif  // MANUAL_LANE_CHANGE_HANDLER_HPP_
