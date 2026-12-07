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

#include "manual_lane_change_handler.hpp"

#include <lanelet2_core/geometry/Lanelet.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace autoware::manual_lane_change_handler
{

namespace
{


std::string direction_to_string(const DIRECTION direction)
{
  return direction == DIRECTION::MANUAL_LEFT    ? std::string("left")
         : direction == DIRECTION::MANUAL_RIGHT ? std::string("right")
                                                : std::string("unknown");
}

bool is_turn_lanelet(const lanelet::ConstLanelet & lanelet)
{
  const std::string turn_direction = lanelet.attributeOr("turn_direction", "none");
  return turn_direction == "left" || turn_direction == "right";
}

// Arc length is computed on the preferred lanelets only, so it is undefined when the route
// contains no lane segment.
lanelet::ConstLanelets collect_preferred_lanelets(
  const LaneletRoute & route, const lanelet::LaneletMapConstPtr & map)
{
  lanelet::ConstLanelets preferred_lanelets;
  preferred_lanelets.reserve(route.segments.size());
  for (const auto & segment : route.segments) {
    if (segment.preferred_primitive.primitive_type == "area") {
      continue;
    }
    if (!map->laneletLayer.exists(segment.preferred_primitive.id)) {
      continue;
    }
    preferred_lanelets.push_back(map->laneletLayer.get(segment.preferred_primitive.id));
  }
  return preferred_lanelets;
}

double remaining_length_to_route_end(
  const lanelet::ConstLanelets & preferred_lanelets, const geometry_msgs::msg::Pose & pose)
{
  double total_length = 0.0;
  for (const auto & lanelet : preferred_lanelets) {
    total_length += static_cast<double>(lanelet::geometry::length2d(lanelet));
  }
  return total_length - lanelet::utils::getArcCoordinates(preferred_lanelets, pose).length;
}

// Primitive order inside a segment is not significant for the route area.
bool is_same_segments(const std::vector<LaneletSegment> & a, const std::vector<LaneletSegment> & b)
{
  if (a.size() != b.size()) {
    return false;
  }
  for (size_t i = 0; i < a.size(); ++i) {
    if (a[i].preferred_primitive.id != b[i].preferred_primitive.id) {
      return false;
    }
    std::unordered_set<int64_t> ids_a;
    std::unordered_set<int64_t> ids_b;
    for (const auto & p : a[i].primitives) {
      ids_a.insert(p.id);
    }
    for (const auto & p : b[i].primitives) {
      ids_b.insert(p.id);
    }
    if (ids_a != ids_b) {
      return false;
    }
  }
  return true;
}

struct DuplicatedPrimitive
{
  int64_t id;
  size_t first_segment;
  size_t second_segment;
};

std::optional<DuplicatedPrimitive> find_duplicated_primitive(
  const std::vector<LaneletSegment> & segments)
{
  std::unordered_map<int64_t, size_t> owner;
  for (size_t i = 0; i < segments.size(); ++i) {
    for (const auto & p : segments[i].primitives) {
      const auto [it, inserted] = owner.emplace(p.id, i);
      if (!inserted) {
        return DuplicatedPrimitive{p.id, it->second, i};
      }
    }
  }
  return std::nullopt;
}
}  // namespace

ManualLaneChangeHandler::ManualLaneChangeHandler(const rclcpp::NodeOptions & options)
: Node("manual_lane_change_handler", options),
  current_route_(nullptr),
  logger_(rclcpp::get_logger("ManualLaneChangeHandler"))
{
  sub_map_ = create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
    "~/input/vector_map", rclcpp::QoS(10).transient_local(),
    [this](const autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg) {
      route_handler_.setMap(*msg);
    });

  sub_odometry_ = create_subscription<nav_msgs::msg::Odometry>(
    "~/input/odometry", rclcpp::QoS(1),
    [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      odometry_ = msg;
      maybe_clear_turn_preference_after_exit();
      maybe_refresh_route_corridor_for_goal();
    });

  sub_route_ = create_subscription<LaneletRoute>(
    "/planning/mission_planning/route", rclcpp::QoS(1).transient_local(),
    std::bind(&ManualLaneChangeHandler::route_callback, this, std::placeholders::_1));

  srv_set_preferred_lane = create_service<SetPreferredLane>(
    "~/set_preferred_lane",
    service_utils::handle_exception(&ManualLaneChangeHandler::set_preferred_lane, this));

  srv_set_turn_preference_ = create_service<SetTurnPreference>(
    "~/set_turn_preference",
    service_utils::handle_exception(&ManualLaneChangeHandler::set_turn_preference, this));

  client_ = this->create_client<SetPreferredPrimitive>(
    "/planning/mission_planning/mission_planner/set_preferred_primitive");

  check_reroute_availability_ =
    declare_parameter<bool>("check_reroute_availability", false);
  force_behavior_planner_on_lane_change_ =
    declare_parameter<bool>("force_behavior_planner_on_lane_change");
  select_planner_service_name_ = declare_parameter<std::string>("select_planner_service");
  corridor_forward_length_ = declare_parameter<double>("corridor.forward_length");
  corridor_refresh_margin_ = declare_parameter<double>("corridor.refresh_margin");
  corridor_refresh_interval_ns_ = static_cast<int64_t>(
    declare_parameter<double>("corridor.refresh_interval") * 1'000'000'000.0);
  corridor_max_path_candidates_ =
    static_cast<size_t>(declare_parameter<int64_t>("corridor.max_path_candidates"));
  corridor_velocity_ref_ = declare_parameter<double>("corridor.velocity_ref");
  corridor_velocity_extension_gain_ = declare_parameter<double>("corridor.velocity_extension_gain");
  corridor_extension_ratio_min_ = declare_parameter<double>("corridor.extension_ratio_min");
  corridor_extension_ratio_max_ = declare_parameter<double>("corridor.extension_ratio_max");
  turn_return_enable_ = declare_parameter<bool>("turn_return.enable");
  turn_return_reject_when_next_is_turn_ =
    declare_parameter<bool>("turn_return.reject_when_next_is_turn");
  turn_return_min_distance_to_turn_ = declare_parameter<double>("turn_return.min_distance_to_turn");
  turn_return_min_return_length_ = declare_parameter<double>("turn_return.min_return_length");
  select_planner_client_ = this->create_client<autoware_planner_selector::srv::SelectPlanner>(
    select_planner_service_name_);
  reroute_service_name_ = declare_parameter<std::string>("reroute_service");
  reroute_client_ =
    this->create_client<autoware_planning_msgs::srv::SetWaypointRoute>(reroute_service_name_);

  pub_processing_time_ = this->create_publisher<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "~/debug/processing_time_ms", 1);
  pub_shift_number_ = this->create_publisher<autoware_internal_debug_msgs::msg::Int32Stamped>(
    "~/debug/shift_number", 1);
}

void ManualLaneChangeHandler::publish_shift_number()
{
  autoware_internal_debug_msgs::msg::Int32Stamped shift_msg;
  shift_msg.stamp = get_clock()->now();
  shift_msg.data = shift_number_;
  pub_shift_number_->publish(shift_msg);
}

std::vector<autoware_planning_msgs::msg::LaneletPrimitive>
ManualLaneChangeHandler::sort_primitives_left_to_right(
  const autoware::route_handler::RouteHandler & route_handler,
  autoware_planning_msgs::msg::LaneletPrimitive preferred_primitive,
  std::vector<autoware_planning_msgs::msg::LaneletPrimitive> primitives)
{
  using Primitive = autoware_planning_msgs::msg::LaneletPrimitive;

  if (preferred_primitive.primitive_type == "area") {
    return primitives;
  }

  std::deque<Primitive> sorted_primitives;

  auto find_primitive = [&](lanelet::Id id) -> std::optional<Primitive> {
    auto it = std::find_if(
      primitives.begin(), primitives.end(), [&](const Primitive & p) { return p.id == id; });
    if (it != primitives.end()) return *it;
    return std::nullopt;
  };

  lanelet::ConstLanelet current = route_handler.getLaneletsFromId(preferred_primitive.id);
  // Walk left lanes
  for (auto left = route_handler.getLeftLanelet(current, true); left;
       left = route_handler.getLeftLanelet(*left, true)) {
    if (auto match = find_primitive(left->id())) {
      sorted_primitives.push_front(*match);
    }
  }

  sorted_primitives.push_back(preferred_primitive);

  // Walk right lanes
  for (auto right = route_handler.getRightLanelet(current, true); right;
       right = route_handler.getRightLanelet(*right, true)) {
    if (auto match = find_primitive(right->id())) {
      sorted_primitives.push_back(*match);
    }
  }

  std::vector<autoware_planning_msgs::msg::LaneletPrimitive> result{
    sorted_primitives.begin(), sorted_primitives.end()};

  // Keep injected / neighbor primitives that are not on the left/right walk from preferred,
  // otherwise the expanded route area is silently dropped.
  for (const auto & p : primitives) {
    if (p.primitive_type == "area") {
      continue;
    }
    const bool kept = std::any_of(
      result.begin(), result.end(), [&](const Primitive & r) { return r.id == p.id; });
    if (!kept) {
      result.push_back(p);
    }
  }

  return result;
}

size_t ManualLaneChangeHandler::expand_segment_with_adjacent_lanes(LaneletSegment & segment)
{
  if (segment.preferred_primitive.primitive_type == "area") {
    return 0;
  }
  if (!lanelet_exists(segment.preferred_primitive.id)) {
    return 0;
  }

  const size_t before = segment.primitives.size();
  const auto preferred_ll = get_lanelet_by_id(segment.preferred_primitive.id);

  std::unordered_set<int64_t> ids;
  std::vector<autoware_planning_msgs::msg::LaneletPrimitive> prims;
  prims.reserve(segment.primitives.size() + 8);

  const auto add_lanelet = [&](const lanelet::ConstLanelet & ll) {
    if (!ids.insert(ll.id()).second) {
      return;
    }
    autoware_planning_msgs::msg::LaneletPrimitive p;
    p.id = ll.id();
    p.primitive_type = "lane";
    prims.push_back(p);
  };

  add_lanelet(preferred_ll);
  for (const auto & existing : segment.primitives) {
    if (existing.primitive_type == "area") {
      continue;
    }
    if (!lanelet_exists(existing.id)) {
      continue;
    }
    add_lanelet(get_lanelet_by_id(existing.id));
  }

  // Full lateral slice for preferred and every existing primitive.
  const auto seed_ids = ids;
  for (const auto id : seed_ids) {
    const auto ll = get_lanelet_by_id(id);
    const auto neighbors =
      lanelet::utils::query::getAllNeighbors(route_handler_.getRoutingGraphPtr(), ll);
    for (const auto & n : neighbors) {
      add_lanelet(n);
    }
    if (const auto left = route_handler_.getLeftLanelet(ll, true, true)) {
      add_lanelet(*left);
    }
    if (const auto right = route_handler_.getRightLanelet(ll, true, true)) {
      add_lanelet(*right);
    }
  }

  if (prims.empty()) {
    prims.push_back(segment.preferred_primitive);
  }

  segment.primitives =
    sort_primitives_left_to_right(route_handler_, segment.preferred_primitive, prims);

  const size_t after = segment.primitives.size();
  return after > before ? (after - before) : 0;
}

void ManualLaneChangeHandler::expand_segments_unique(
  std::vector<LaneletSegment> & segments, const size_t from)
{
  // A lanelet listed in two segments makes the route looped (isRouteLooped), so each ID gets a
  // single owner: the segment where it is preferred, otherwise the first segment listing it.
  std::unordered_map<int64_t, size_t> owner;
  for (size_t i = 0; i < segments.size(); ++i) {
    owner[segments[i].preferred_primitive.id] = i;
  }
  for (size_t i = 0; i < segments.size(); ++i) {
    for (const auto & p : segments[i].primitives) {
      owner.emplace(p.id, i);
    }
  }

  for (size_t i = from; i < segments.size(); ++i) {
    auto & seg = segments[i];
    if (seg.preferred_primitive.primitive_type == "area") {
      continue;
    }
    expand_segment_with_adjacent_lanes(seg);
    std::vector<autoware_planning_msgs::msg::LaneletPrimitive> kept;
    kept.reserve(seg.primitives.size());
    for (const auto & p : seg.primitives) {
      const auto [it, inserted] = owner.emplace(p.id, i);
      if (inserted || it->second == i) {
        kept.push_back(p);
      }
    }
    if (std::none_of(kept.begin(), kept.end(), [&](const auto & p) {
          return p.id == seg.preferred_primitive.id;
        })) {
      kept.push_back(seg.preferred_primitive);
    }
    seg.primitives = sort_primitives_left_to_right(route_handler_, seg.preferred_primitive, kept);
  }
}

bool ManualLaneChangeHandler::is_looped_with_log(const std::vector<LaneletSegment> & segments) const
{
  const auto duplicated = find_duplicated_primitive(segments);
  if (!duplicated) {
    return false;
  }
  RCLCPP_INFO_STREAM(
    logger_, "Route area would be looped: lanelet "
               << duplicated->id << " is listed in segment " << duplicated->first_segment
               << " (preferred " << segments[duplicated->first_segment].preferred_primitive.id
               << ") and segment " << duplicated->second_segment << " (preferred "
               << segments[duplicated->second_segment].preferred_primitive.id << ").");
  return true;
}

size_t ManualLaneChangeHandler::rebuild_route_corridor_from_ego(
  LaneletRoute & route, const int64_t ego_lanelet_id, const double forward_length_override)
{
  if (!lanelet_exists(ego_lanelet_id)) {
    return 0;
  }

  const auto ego_ll = get_lanelet_by_id(ego_lanelet_id);
  geometry_msgs::msg::Pose ego_pose;
  if (odometry_) {
    ego_pose = odometry_->pose.pose;
  } else if (!ego_ll.centerline().empty()) {
    const auto & p = ego_ll.centerline().front();
    ego_pose.position.x = p.x();
    ego_pose.position.y = p.y();
    ego_pose.position.z = p.z();
    ego_pose.orientation.w = 1.0;
  }

  std::unordered_set<int64_t> route_lanelet_ids;
  for (const auto & seg : route.segments) {
    for (const auto & p : seg.primitives) {
      route_lanelet_ids.insert(p.id);
    }
  }
  manual_lane_change_controller::CorridorSearchParams search_params;
  search_params.forward_length =
    forward_length_override > 0.0 ? forward_length_override : corridor_forward_length_;
  search_params.max_path_candidates = corridor_max_path_candidates_;
  if (is_turn_preference_active()) {
    search_params.preferred_branch = current_branch_kind_;
  }
  const auto steps = manual_lane_change_controller::search_corridor(
    route_handler_, ego_ll, ego_pose, route_lanelet_ids, search_params);
  if (steps.size() < 2) {
    return 0;
  }

  const auto make_primitive = [](const lanelet::ConstLanelet & ll) {
    autoware_planning_msgs::msg::LaneletPrimitive p;
    p.id = ll.id();
    p.primitive_type = "lane";
    return p;
  };

  // Pass 1: one segment per corridor step. Lanelets left by a lane change inside the step stay
  // in that segment only.
  std::vector<LaneletSegment> new_segments;
  new_segments.reserve(steps.size());
  for (const auto & step : steps) {
    LaneletSegment seg;
    seg.preferred_primitive = make_primitive(step.preferred);
    seg.primitives.push_back(seg.preferred_primitive);
    for (const auto & ll : step.lateral_from) {
      seg.primitives.push_back(make_primitive(ll));
    }
    new_segments.push_back(std::move(seg));
  }

  // Pass 2: add lateral neighbors not owned by another segment.
  expand_segments_unique(new_segments, 0);

  if (is_looped_with_log(new_segments)) {
    // Last resort: a preferred-only corridor still extends the longitudinal route area.
    for (auto & seg : new_segments) {
      seg.primitives.clear();
      seg.primitives.push_back(seg.preferred_primitive);
    }
    if (autoware::route_handler::RouteHandler::isRouteLooped(new_segments)) {
      return 0;
    }
  }


  route.segments = std::move(new_segments);
  route.start_pose = odometry_ ? odometry_->pose.pose : route.start_pose;
  // route.goal_pose is deliberately left untouched: the mission goal belongs to the user.
  return route.segments.size();
}

void ManualLaneChangeHandler::clear_turn_preference()
{
  current_branch_kind_ = BranchKind::Straight;
  pending_exit_lanelet_id_ = 0;
  turn_preference_engaged_ = false;
  keep_corridor_extension_until_auto_ = false;
}

bool ManualLaneChangeHandler::is_turn_preference_active() const
{
  return turn_preference_engaged_;
}

bool ManualLaneChangeHandler::should_keep_corridor_extension() const
{
  return shift_number_ != 0 || turn_preference_engaged_ || keep_corridor_extension_until_auto_;
}

double ManualLaneChangeHandler::compute_corridor_extension_ratio() const
{
  if (!odometry_ || !should_keep_corridor_extension() || is_turn_preference_active()) {
    return 1.0;
  }

  const auto & linear = odometry_->twist.twist.linear;
  const double velocity = std::hypot(linear.x, linear.y);
  if (corridor_velocity_ref_ <= 0.0) {
    return std::clamp(1.0, corridor_extension_ratio_min_, corridor_extension_ratio_max_);
  }

  const double raw_ratio =
    1.0 + corridor_velocity_extension_gain_ * (velocity / corridor_velocity_ref_);
  return std::clamp(raw_ratio, corridor_extension_ratio_min_, corridor_extension_ratio_max_);
}

bool ManualLaneChangeHandler::route_contains_lanelet_id(
  const LaneletRoute & route, const int64_t lanelet_id) const
{
  for (const auto & seg : route.segments) {
    if (seg.preferred_primitive.id == lanelet_id) {
      return true;
    }
    for (const auto & p : seg.primitives) {
      if (p.id == lanelet_id) {
        return true;
      }
    }
  }
  return false;
}

std::optional<int64_t> ManualLaneChangeHandler::resolve_ego_lanelet_id() const
{
  if (!odometry_ || !current_route_ || !route_handler_.getLaneletMapPtr()) {
    return std::nullopt;
  }

  lanelet::ConstLanelet within_ll;
  const bool has_within =
    route_handler_.getClosestLaneletWithinRoute(odometry_->pose.pose, &within_ll);

  lanelet::ConstLanelet map_ego = within_ll;
  const auto road_lanelets = lanelet::utils::query::roadLanelets(
    lanelet::utils::query::laneletLayer(route_handler_.getLaneletMapPtr()));
  if (!lanelet::utils::query::getClosestLanelet(road_lanelets, odometry_->pose.pose, &map_ego)) {
    if (!has_within) {
      return std::nullopt;
    }
    return static_cast<int64_t>(within_ll.id());
  }

  const bool ego_inside_within =
    has_within && lanelet::utils::isInLanelet(odometry_->pose.pose, within_ll);
  return ego_inside_within ? static_cast<int64_t>(within_ll.id())
                           : static_cast<int64_t>(map_ego.id());
}

void ManualLaneChangeHandler::maybe_clear_turn_preference_after_exit()
{
  // After the chosen turn exit is passed, release only the branch selection state so the next
  // intersection can be stepped again. Keep corridor/DA extension until AUTO is pressed.
  if (!is_turn_preference_active() || pending_exit_lanelet_id_ == 0 || !odometry_) {
    return;
  }
  if (!lanelet_exists(pending_exit_lanelet_id_)) {
    turn_preference_engaged_ = false;
    current_branch_kind_ = BranchKind::Straight;
    pending_exit_lanelet_id_ = 0;
    return;
  }

  const auto exit_ll = get_lanelet_by_id(pending_exit_lanelet_id_);
  if (lanelet::utils::isInLanelet(odometry_->pose.pose, exit_ll)) {
    return;
  }

  const auto ego_id = resolve_ego_lanelet_id();
  if (!ego_id || !current_route_) {
    return;
  }

  bool saw_exit = false;
  for (const auto & seg : current_route_->segments) {
    if (seg.preferred_primitive.id == pending_exit_lanelet_id_) {
      saw_exit = true;
      continue;
    }
    if (saw_exit && seg.preferred_primitive.id == *ego_id) {
      RCLCPP_INFO(
        logger_,
        "Turn exit %ld passed; branch selection cleared, corridor extension kept until AUTO.",
        pending_exit_lanelet_id_);
      turn_preference_engaged_ = false;
      current_branch_kind_ = BranchKind::Straight;
      pending_exit_lanelet_id_ = 0;
      keep_corridor_extension_until_auto_ = true;
      return;
    }
  }
}

void ManualLaneChangeHandler::maybe_refresh_route_corridor_for_goal()
{
  // Corridor extension runs during an active manual LEFT/RIGHT override or turn preference.
  if (!odometry_ || !current_route_ || !route_handler_.getLaneletMapPtr()) {
    return;
  }
  if (corridor_refresh_in_flight_) {
    return;
  }
  if (!client_->service_is_ready()) {
    return;
  }
  if (!should_keep_corridor_extension() || suppress_proactive_corridor_after_auto_) {
    return;
  }

  const double extension_ratio = std::max(0.1, compute_corridor_extension_ratio());
  const double effective_forward_length = corridor_forward_length_ * extension_ratio;
  const double effective_refresh_margin = corridor_refresh_margin_ * extension_ratio;
  const int64_t effective_refresh_interval_ns = static_cast<int64_t>(
    (static_cast<double>(corridor_refresh_interval_ns_) / extension_ratio));

  const int64_t now_ns = get_clock()->now().nanoseconds();
  if (
    last_corridor_refresh_attempt_ns_ > 0 &&
    (now_ns - last_corridor_refresh_attempt_ns_) < effective_refresh_interval_ns) {
    return;
  }

  LaneletRoute route = *current_route_;
  if (route.segments.size() < 2) {
    return;
  }

  const auto preferred_lls = collect_preferred_lanelets(route, route_handler_.getLaneletMapPtr());
  if (preferred_lls.empty()) {
    return;
  }

  const double remaining_corridor =
    remaining_length_to_route_end(preferred_lls, odometry_->pose.pose);

  lanelet::ConstLanelet within_ll;
  const bool has_within =
    route_handler_.getClosestLaneletWithinRoute(odometry_->pose.pose, &within_ll);

  lanelet::ConstLanelet map_ego = within_ll;
  const auto road_lanelets = lanelet::utils::query::roadLanelets(
    lanelet::utils::query::laneletLayer(route_handler_.getLaneletMapPtr()));
  if (!lanelet::utils::query::getClosestLanelet(road_lanelets, odometry_->pose.pose, &map_ego)) {
    return;
  }
  const bool ego_inside_within =
    has_within && lanelet::utils::isInLanelet(odometry_->pose.pose, within_ll);
  const int64_t ego_lanelet_id =
    ego_inside_within ? static_cast<int64_t>(within_ll.id()) : static_cast<int64_t>(map_ego.id());
  const bool ego_outside_corridor =
    has_within && static_cast<int64_t>(within_ll.id()) != ego_lanelet_id;

  const bool ego_on_preferred = std::any_of(
    preferred_lls.begin(), preferred_lls.end(),
    [&](const lanelet::ConstLanelet & ll) { return ll.id() == ego_lanelet_id; });

  // Genuine mid-LC: ego and the segment preferred are map left/right neighbors.
  // If preferred has drifted onto another branch (not laterally adjacent), that is NOT an
  // in-progress LC — realign from ego. Logs showed ego 121001901 stuck with shift=-1 while
  // preferred stayed on a disconnected loop because the broad !ego_on_preferred guard blocked.
  int64_t preferred_at_ego_seg = -1;
  bool preferred_is_lateral_neighbor = false;
  if (!ego_on_preferred && !ego_outside_corridor && shift_number_ != 0 && lanelet_exists(ego_lanelet_id)) {
    for (const auto & seg : route.segments) {
      const bool has_ego =
        seg.preferred_primitive.id == ego_lanelet_id ||
        std::any_of(seg.primitives.begin(), seg.primitives.end(), [&](const auto & p) {
          return p.id == ego_lanelet_id;
        });
      if (!has_ego || seg.preferred_primitive.primitive_type == "area") {
        continue;
      }
      preferred_at_ego_seg = seg.preferred_primitive.id;
      if (!lanelet_exists(preferred_at_ego_seg) || preferred_at_ego_seg == ego_lanelet_id) {
        break;
      }
      const auto ego_ll_ref = get_lanelet_by_id(ego_lanelet_id);
      const auto left = route_handler_.getLeftLanelet(ego_ll_ref, true, true);
      const auto right = route_handler_.getRightLanelet(ego_ll_ref, true, true);
      preferred_is_lateral_neighbor =
        (left && static_cast<int64_t>(left->id()) == preferred_at_ego_seg) ||
        (right && static_cast<int64_t>(right->id()) == preferred_at_ego_seg);
      break;
    }
  }

  const bool lane_change_in_progress =
    shift_number_ != 0 && !ego_on_preferred && !ego_outside_corridor &&
    preferred_is_lateral_neighbor;

  // Preferred on a non-adjacent / other-branch lane: rebuild from ego and re-apply shift.
  // Skip only while a true lateral LC is in progress.
  const bool need_preferred_realign =
    !lane_change_in_progress && !ego_outside_corridor && !ego_on_preferred;
  // Proactive refresh must use refresh_margin hysteresis. Using forward_length here republished
  // the route ~every 2s (22x set_preferred success in one run) and BPP path stopped updating.
  // LEFT/RIGHT already re-extends short corridors in process_lane_change_request.
  const bool corridor_needs_extend = remaining_corridor <= effective_refresh_margin;
  // Do NOT trigger on near_goal/past_goal alone. After a short corridor rebuild, goal projects
  // onto the corridor end so near_goal/past_goal stay true and thrash every refresh.
  const bool need_rebuild =
    ego_outside_corridor || corridor_needs_extend || need_preferred_realign;

  if (!need_rebuild) {
    return;
  }

  // During a true lateral LC, extend along the preferred (target) lane. Otherwise seed from ego
  // so a drifted/other-branch preferred is rebuilt around the current lane (+ shift re-apply).
  int64_t rebuild_seed_id = ego_lanelet_id;
  if (lane_change_in_progress && preferred_at_ego_seg > 0) {
    rebuild_seed_id = preferred_at_ego_seg;
  }


  const size_t rebuilt_n =
    rebuild_route_corridor_from_ego(route, rebuild_seed_id, effective_forward_length);
  last_corridor_refresh_attempt_ns_ = now_ns;
  if (rebuilt_n == 0) {
    return;
  }
  // Re-apply shift ONLY when realigning a drifted preferred onto ego. If ego is already on
  // preferred (longitudinal extend) or a lateral LC is in progress, apply_shift would push
  // preferred one more lane away and re-enter perpetual mid-LC (log: ego_on_preferred rebuild
  // then immediately skip_lc_in_progress with neighbor preferred).
  const bool reapply_shift = need_preferred_realign && shift_number_ != 0;
  if (reapply_shift && !apply_shift_number_to_route(route)) {
    RCLCPP_WARN(
      logger_, "Proactive corridor refresh skipped: failed to re-apply shift_number=%d",
      static_cast<int>(shift_number_));
    return;
  }
  if (is_same_segments(route.segments, current_route_->segments)) {
    return;
  }

  std::vector<LaneletPrimitive> preferred;
  preferred.reserve(route.segments.size());
  for (const auto & seg : route.segments) {
    preferred.push_back(seg.preferred_primitive);
  }

  auto req = std::make_shared<SetPreferredPrimitive::Request>();
  req->preferred_primitives = preferred;
  req->segments = route.segments;
  req->reset = false;
  req->uuid = current_route_->uuid;

  corridor_refresh_in_flight_ = true;
  client_->async_send_request(
    req, [this](rclcpp::Client<SetPreferredPrimitive>::SharedFuture future) {
      corridor_refresh_in_flight_ = false;
      auto response = future.get();
      if (!response->status.success) {
        RCLCPP_WARN(
          logger_, "Proactive corridor refresh failed: %s", response->status.message.c_str());
      } else {
        // Wake BPP after corridor/DA updates (LC already selects behavior; refresh did not).
        request_behavior_planner_for_lane_change();
      }
    });
}

bool ManualLaneChangeHandler::apply_shift_number_to_route(LaneletRoute & route)
{
  if (shift_number_ == 0 || route.segments.empty()) {
    return true;
  }

  const bool want_left = shift_number_ < 0;
  const size_t steps = static_cast<size_t>(std::abs(shift_number_));

  for (auto & seg : route.segments) {
    if (
      seg.preferred_primitive.primitive_type == "area" ||
      !lanelet_exists(seg.preferred_primitive.id)) {
      continue;
    }
    lanelet::ConstLanelet current = get_lanelet_by_id(seg.preferred_primitive.id);
    for (size_t i = 0; i < steps; ++i) {
      const auto neighbor = want_left ? route_handler_.getLeftLanelet(current, true, true)
                                      : route_handler_.getRightLanelet(current, true, true);
      if (!neighbor) {
        break;
      }
      current = *neighbor;
    }
    if (current.id() == seg.preferred_primitive.id) {
      continue;
    }
    LaneletPrimitive preferred;
    preferred.id = current.id();
    preferred.primitive_type = "lane";
    seg.preferred_primitive = preferred;
    if (std::none_of(seg.primitives.begin(), seg.primitives.end(), [&](const auto & p) {
          return p.id == preferred.id;
        })) {
      seg.primitives.push_back(preferred);
    }
  }

  expand_segments_unique(route.segments, 0);
  if (!is_looped_with_log(route.segments)) {
    return route.segments.size() >= 2;
  }

  for (auto & seg : route.segments) {
    seg.primitives.clear();
    seg.primitives.push_back(seg.preferred_primitive);
  }
  if (!is_looped_with_log(route.segments)) {
    return route.segments.size() >= 2;
  }

  std::unordered_set<int64_t> seen_preferred;
  std::vector<LaneletSegment> deduped;
  deduped.reserve(route.segments.size());
  for (const auto & seg : route.segments) {
    if (!seen_preferred.insert(seg.preferred_primitive.id).second) {
      break;
    }
    deduped.push_back(seg);
  }
  if (deduped.size() < 2 || is_looped_with_log(deduped)) {
    return false;
  }
  route.segments = std::move(deduped);
  return true;
}

bool ManualLaneChangeHandler::is_ego_inside_baseline_route() const
{
  if (!odometry_ || !baseline_route_ || !route_handler_.getLaneletMapPtr()) {
    return false;
  }
  const auto & pose = odometry_->pose.pose;
  for (const auto & seg : baseline_route_->segments) {
    for (const auto & primitive : seg.primitives) {
      if (primitive.primitive_type == "area") {
        continue;
      }
      if (!lanelet_exists(primitive.id)) {
        continue;
      }
      if (lanelet::utils::isInLanelet(pose, get_lanelet_by_id(primitive.id))) {
        return true;
      }
    }
  }
  return false;
}

bool ManualLaneChangeHandler::is_ego_past_baseline_goal() const
{
  if (!odometry_ || !baseline_route_ || !route_handler_.getLaneletMapPtr()) {
    return false;
  }
  const auto preferred_lls =
    collect_preferred_lanelets(*baseline_route_, route_handler_.getLaneletMapPtr());
  if (preferred_lls.empty()) {
    return false;
  }
  const double ego_s =
    lanelet::utils::getArcCoordinates(preferred_lls, odometry_->pose.pose).length;
  const double goal_s =
    lanelet::utils::getArcCoordinates(preferred_lls, baseline_route_->goal_pose).length;
  return ego_s > goal_s + 1.0;
}

std::pair<bool, std::string> ManualLaneChangeHandler::request_reroute_to_original_goal()
{
  if (!baseline_route_) {
    return {false, "AUTO: the original route is not available."};
  }
  if (!reroute_client_->service_is_ready()) {
    return {false, "AUTO: " + reroute_service_name_ + " is not available."};
  }

  auto req = std::make_shared<autoware_planning_msgs::srv::SetWaypointRoute::Request>();
  req->header.frame_id = "map";
  req->header.stamp = get_clock()->now();
  req->goal_pose = baseline_route_->goal_pose;
  req->allow_modification = baseline_route_->allow_modification;

  RCLCPP_INFO(
    logger_, "AUTO outside the original route: rerouting to the original goal (%.2f, %.2f).",
    req->goal_pose.position.x, req->goal_pose.position.y);
  reroute_client_->async_send_request(
    req,
    [this](rclcpp::Client<autoware_planning_msgs::srv::SetWaypointRoute>::SharedFuture future) {
      const auto response = future.get();
      if (!response->status.success) {
        RCLCPP_WARN(
          logger_, "Reroute to the original goal failed: %s", response->status.message.c_str());
      }
    });
  return {true, "Manual lane selection to AUTO: rerouting to the original goal requested."};
}

void ManualLaneChangeHandler::route_callback(const LaneletRoute::ConstSharedPtr msg)
{
  RCLCPP_INFO(logger_, "Received new route with %zu segments", msg->segments.size());
  auto route = *msg;
  route_handler_.setRoute(*msg);

  std::for_each(route.segments.begin(), route.segments.end(), [&](auto & segment) {
    if (segment.preferred_primitive.primitive_type == "area") {
      return;
    }
    segment.primitives = sort_primitives_left_to_right(
      route_handler_, segment.preferred_primitive, segment.primitives);
  });

  if (!current_route_) {
    shift_number_ = 0;
    publish_shift_number();
    clear_turn_preference();
  }

  const bool uuid_changed = current_route_ && msg->uuid != current_route_->uuid;
  if (uuid_changed) {
    RCLCPP_INFO(logger_, "Resetting shift number due to route UUID change.");
    shift_number_ = 0;
    publish_shift_number();
    clear_turn_preference();
  }

  if (route.segments.empty()) {
    baseline_route_.reset();
    // ARRIVED / ClearRoute publishes an empty route before a new goal.
    suppress_proactive_corridor_after_auto_ = false;
    clear_turn_preference();
  } else if (!baseline_route_ || uuid_changed || !current_route_) {
    // Snapshot the original goal corridor only; a same-UUID rebuild must not replace it.
    baseline_route_ = std::make_shared<LaneletRoute>(route);
  }

  current_route_ = std::make_shared<LaneletRoute>(route);
  route_handler_.setRoute(*current_route_);
}

void ManualLaneChangeHandler::set_preferred_lane(
  const SetPreferredLane::Request::SharedPtr req, const SetPreferredLane::Response::SharedPtr res)
{
  const bool is_auto_reset = req->lane_change_direction == SetPreferredLane::Request::AUTO;
  const bool is_manual_direction =
    req->lane_change_direction == SetPreferredLane::Request::LEFT ||
    req->lane_change_direction == SetPreferredLane::Request::RIGHT;

  // Wait for the service to be available
  if (!client_->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(logger_, "Service /planning/set_preferred_primitive not available.");
    res->status.success = false;
    res->status.message = "Service /planning/set_preferred_primitive not available.";
    return;
  }

  if (!current_route_ || current_route_->segments.empty()) {
    RCLCPP_WARN(logger_, "Rejected manual lane change: no current route available.");
    res->status.success = false;
    res->status.message = "No current route available.";
    return;
  }

  if (!odometry_ || !route_handler_.getLaneletMapPtr()) {
    RCLCPP_WARN(logger_, "Rejected manual lane change: odometry or map is not available yet.");
    res->status.success = false;
    res->status.message = "Odometry or map is not available yet.";
    return;
  }

  // AUTO restores the saved original route and must be able to cancel the manual override even
  // while a lane change module is still running. On the real vehicle, perception/start/goal
  // modules also keep reroute_availability false during normal lane driving, so only enforce
  // this gate when check_reroute_availability_ is explicitly enabled.
  const auto reroute_availability = sub_reroute_availability_.take_data();
  if (
    check_reroute_availability_ && !is_auto_reset &&
    (!reroute_availability || !reroute_availability->availability)) {
    RCLCPP_WARN(
      logger_,
      "Rejected manual lane change: reroute_availability is false. Wait for current scenario.");
    res->status.success = false;
    res->status.message = "Not in lane driving state. Wait for the current scenario to end.";
    return;
  }

  if (current_route_->segments.front().preferred_primitive.primitive_type == "area") {
    RCLCPP_WARN(logger_, "Rejected manual lane change: first route segment is an area.");
    res->status.success = false;
    res->status.message =
      "Manual lane change is not supported when the first route segment is an area.";
    return;
  }

  // The saved original route cannot be restored once ego has left it or passed its goal; plan a
  // new route to the original goal instead.
  if (is_auto_reset && (!is_ego_inside_baseline_route() || is_ego_past_baseline_goal())) {
    const auto reroute_result = request_reroute_to_original_goal();
    res->status.success = reroute_result.first;
    res->status.message = reroute_result.second;
    if (reroute_result.first) {
      shift_number_ = 0;
      publish_shift_number();
      clear_turn_preference();
      suppress_proactive_corridor_after_auto_ = true;
      request_behavior_planner_for_lane_change();
    } else {
      RCLCPP_WARN(logger_, "AUTO reroute rejected: %s", reroute_result.second.c_str());
    }
    return;
  }

  lanelet::ConstLanelet closest_lanelet =
    get_lanelet_by_id(current_route_->segments.front().preferred_primitive.id);
  const bool found_closest_lane =
    route_handler_.getClosestLaneletWithinRoute(odometry_->pose.pose, &closest_lanelet);

  // The map-closest road lanelet is the lane ego actually occupies outside the route area.
  // When ego is physically inside closest_lanelet (within route), keep closest_lanelet so
  // overlapping intersection turn lanelets outside the route cannot hijack ego_lanelet_id.
  lanelet::ConstLanelet map_ego = closest_lanelet;
  const auto road_lanelets = lanelet::utils::query::roadLanelets(
    lanelet::utils::query::laneletLayer(route_handler_.getLaneletMapPtr()));
  const bool found_map_ego =
    lanelet::utils::query::getClosestLanelet(road_lanelets, odometry_->pose.pose, &map_ego);

  if (!found_closest_lane && !found_map_ego) {
    RCLCPP_WARN(logger_, "Rejected manual lane change: failed to find closest lanelet.");
    res->status.success = false;
    res->status.message = "Failed to find closest lanelet.";
    return;
  }

  const bool ego_inside_route_lane =
    found_closest_lane && lanelet::utils::isInLanelet(odometry_->pose.pose, closest_lanelet);
  const int64_t ego_lanelet_id = ego_inside_route_lane
                                   ? static_cast<int64_t>(closest_lanelet.id())
                                   : (found_map_ego ? static_cast<int64_t>(map_ego.id())
                                                    : static_cast<int64_t>(closest_lanelet.id()));

  RCLCPP_INFO_STREAM(
    logger_, "Closest lanelet ID to ego: "
               << ego_lanelet_id << " (map=" << (found_map_ego ? map_ego.id() : -1)
               << ", within_route=" << (found_closest_lane ? closest_lanelet.id() : -1) << ")");

  LaneChangeRequestResult lane_change_request_result =
    this->process_lane_change_request(ego_lanelet_id, req);

  if (!lane_change_request_result.success) {
    RCLCPP_WARN(
      logger_, "Rejected manual lane change: %s", lane_change_request_result.message.c_str());
    res->status.success = false;
    res->status.message = lane_change_request_result.message;
    return;
  }

  // Switch before the preferred update so the behavior stack already owns the trajectory when
  // the new route area arrives; the diffusion planner ignores preferred primitives.
  if (is_manual_direction || is_auto_reset) {
    request_behavior_planner_for_lane_change();
  }

  std::shared_ptr<SetPreferredPrimitive::Request> set_preferred_primitive_req =
    std::make_shared<SetPreferredPrimitive::Request>();
  set_preferred_primitive_req->preferred_primitives =
    lane_change_request_result.preferred_primitives;
  set_preferred_primitive_req->segments = lane_change_request_result.segments;
  set_preferred_primitive_req->reset = is_auto_reset;
  set_preferred_primitive_req->uuid = current_route_->uuid;

  // Armed even if the mission reset fails later; cleared on an empty route and on LEFT/RIGHT.
  // AUTO stops turn-driven DA extension; LEFT/RIGHT (and turn) may extend again.
  if (is_auto_reset) {
    suppress_proactive_corridor_after_auto_ = true;
    keep_corridor_extension_until_auto_ = false;
  }
  if (is_manual_direction) {
    suppress_proactive_corridor_after_auto_ = false;
    // Keep rolling DA extension until AUTO even if a same-mission route update races shift_number.
    keep_corridor_extension_until_auto_ = true;
  }

  // Never block on the future here: the mission response and route callback need this executor.

  auto future = client_->async_send_request(
    set_preferred_primitive_req,
    [this, is_manual_direction](rclcpp::Client<SetPreferredPrimitive>::SharedFuture future) {
      auto response = future.get();
      if (response->status.success) {
        RCLCPP_INFO(
          this->get_logger(), "Lane change request successful: %s",
          response->status.message.c_str());
        // Re-assert in case the planner switcher or a startup request raced us.
        if (is_manual_direction) {
          request_behavior_planner_for_lane_change();
        }
      } else {
        RCLCPP_WARN(
          this->get_logger(), "Failed to set preferred primitive: %s",
          response->status.message.c_str());
      }
    });

  res->status.success = lane_change_request_result.success;
  res->status.message = lane_change_request_result.message;
}

void ManualLaneChangeHandler::set_turn_preference(
  const SetTurnPreference::Request::SharedPtr req, const SetTurnPreference::Response::SharedPtr res)
{
  const bool step_left = req->step_direction == SetTurnPreference::Request::STEP_LEFT;
  const bool step_right = req->step_direction == SetTurnPreference::Request::STEP_RIGHT;
  const bool set_straight = req->step_direction == SetTurnPreference::Request::SET_STRAIGHT;
  if (!step_left && !step_right && !set_straight) {
    res->status.success = false;
    res->status.message = "invalid step_direction";
    return;
  }

  // Snapshot before any tentative mutation. Failures must keep the published path and must not
  // stop an already-running corridor/DA extension (until AUTO).
  const BranchKind prev_branch = current_branch_kind_;
  const int64_t prev_exit = pending_exit_lanelet_id_;
  const bool prev_engaged = turn_preference_engaged_;
  const bool prev_keep_extension = keep_corridor_extension_until_auto_;

  const auto restore_previous = [&]() {
    current_branch_kind_ = prev_branch;
    pending_exit_lanelet_id_ = prev_exit;
    turn_preference_engaged_ = prev_engaged;
    // Never drop DA extension on turn failure.
    keep_corridor_extension_until_auto_ =
      prev_keep_extension || prev_engaged || keep_corridor_extension_until_auto_;
    if (should_keep_corridor_extension()) {
      suppress_proactive_corridor_after_auto_ = false;
    }
  };

  const auto reject_keep_current = [&](const std::string & message) {
    restore_previous();
    RCLCPP_WARN(
      logger_,
      "Turn preference rejected (%s); keeping current path and corridor/DA extension.",
      message.c_str());
    res->status.success = false;
    res->status.message = message;
  };

  if (!client_->wait_for_service(std::chrono::seconds(5))) {
    reject_keep_current("unable to find: preferred_primitive service unavailable");
    return;
  }
  if (!current_route_ || current_route_->segments.empty()) {
    reject_keep_current("unable to find: no current route available");
    return;
  }
  if (!odometry_ || !route_handler_.getLaneletMapPtr()) {
    reject_keep_current("unable to find: odometry or map unavailable");
    return;
  }

  const auto ego_lanelet_id_opt = resolve_ego_lanelet_id();
  if (!ego_lanelet_id_opt || !lanelet_exists(*ego_lanelet_id_opt)) {
    reject_keep_current("unable to find: closest lanelet");
    return;
  }
  const int64_t ego_lanelet_id = *ego_lanelet_id_opt;
  const auto ego_ll = get_lanelet_by_id(ego_lanelet_id);

  const auto branches = manual_lane_change_controller::list_first_intersection_branches(
    route_handler_, ego_ll, corridor_forward_length_);
  if (branches.size() != 4) {
    reject_keep_current("blocked");
    return;
  }

  size_t next_index = static_cast<size_t>(BranchKind::Straight);
  if (set_straight) {
    // Absolute force: always select Straight when that exit exists.
    next_index = static_cast<size_t>(BranchKind::Straight);
  } else {
    size_t current_index = static_cast<size_t>(current_branch_kind_);
    if (current_index >= branches.size() || !branches[current_index].available) {
      current_index = static_cast<size_t>(BranchKind::Straight);
    }
    next_index = step_left ? (current_index + branches.size() - 1) % branches.size()
                           : (current_index + 1) % branches.size();
  }
  const auto & next_branch = branches[next_index];
  if (!next_branch.available) {
    reject_keep_current("blocked");
    return;
  }

  // Tentative state used only for corridor search ranking.
  current_branch_kind_ = next_branch.kind;
  pending_exit_lanelet_id_ = static_cast<int64_t>(next_branch.exit_lanelet_id);
  turn_preference_engaged_ = true;

  LaneletRoute route = *current_route_;
  const size_t rebuilt_n = rebuild_route_corridor_from_ego(route, ego_lanelet_id);


  if (rebuilt_n == 0) {
    reject_keep_current("unable to find: corridor rebuild failed");
    return;
  }

  // Left/Right must actually appear in the rebuilt corridor; otherwise keep the current path.
  if (
    next_branch.kind != BranchKind::Straight &&
    !route_contains_lanelet_id(route, static_cast<int64_t>(next_branch.exit_lanelet_id))) {
    // Also accept a preferred turn_direction match if the exit id differs by mapping.
    bool found_turn = false;
    for (const auto & seg : route.segments) {
      if (!lanelet_exists(seg.preferred_primitive.id)) {
        continue;
      }
      const auto ll = get_lanelet_by_id(seg.preferred_primitive.id);
      const std::string turn_direction = ll.attributeOr("turn_direction", "none");
      if (
        (next_branch.kind == BranchKind::Left && turn_direction == "left") ||
        (next_branch.kind == BranchKind::Right && turn_direction == "right")) {
        pending_exit_lanelet_id_ = seg.preferred_primitive.id;
        found_turn = true;
        break;
      }
    }
    if (!found_turn) {
      reject_keep_current("unable to find: preferred turn direction");
      return;
    }
  } else if (next_branch.kind != BranchKind::Straight) {
    pending_exit_lanelet_id_ = static_cast<int64_t>(next_branch.exit_lanelet_id);
    for (const auto & seg : route.segments) {
      if (!lanelet_exists(seg.preferred_primitive.id)) {
        continue;
      }
      const auto ll = get_lanelet_by_id(seg.preferred_primitive.id);
      const std::string turn_direction = ll.attributeOr("turn_direction", "none");
      if (
        (next_branch.kind == BranchKind::Left && turn_direction == "left") ||
        (next_branch.kind == BranchKind::Right && turn_direction == "right")) {
        pending_exit_lanelet_id_ = seg.preferred_primitive.id;
        break;
      }
    }
  }

  suppress_proactive_corridor_after_auto_ = false;
  keep_corridor_extension_until_auto_ = true;

  std::vector<LaneletPrimitive> preferred;
  preferred.reserve(route.segments.size());
  for (const auto & seg : route.segments) {
    preferred.push_back(seg.preferred_primitive);
  }

  auto set_req = std::make_shared<SetPreferredPrimitive::Request>();
  set_req->preferred_primitives = preferred;
  set_req->segments = route.segments;
  set_req->reset = false;
  set_req->uuid = current_route_->uuid;

  request_behavior_planner_for_lane_change();

  client_->async_send_request(
    set_req, [this](rclcpp::Client<SetPreferredPrimitive>::SharedFuture future) {
      const auto response = future.get();
      if (!response->status.success) {
        RCLCPP_WARN(
          logger_, "Turn preference corridor update failed: %s", response->status.message.c_str());
      } else {
        // Route is updated only after this response; re-wake BPP so it replans on the new corridor
        // (LEFT/RIGHT already does this in set_preferred_lane success callback).
        request_behavior_planner_for_lane_change();
      }
    });

  const std::string selected =
    manual_lane_change_controller::branch_kind_to_string(current_branch_kind_);
  RCLCPP_INFO(
    logger_, "Turn preference selected: %s (exit=%ld)", selected.c_str(), pending_exit_lanelet_id_);
  res->status.success = true;
  res->status.message = selected;
}

void ManualLaneChangeHandler::request_behavior_planner_for_lane_change()
{
  if (!force_behavior_planner_on_lane_change_) {
    return;
  }
  request_planner_selection("behavior");
}

void ManualLaneChangeHandler::request_planner_selection(const std::string & planner)
{
  if (!select_planner_client_) {
    return;
  }
  if (!select_planner_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      logger_, *get_clock(), 5000, "Cannot select planner '%s': %s is not available.",
      planner.c_str(), select_planner_service_name_.c_str());
    return;
  }

  auto req = std::make_shared<autoware_planner_selector::srv::SelectPlanner::Request>();
  req->planner = planner;
  select_planner_client_->async_send_request(
    req, [this, planner](
           rclcpp::Client<autoware_planner_selector::srv::SelectPlanner>::SharedFuture future) {
      const auto response = future.get();
      if (!response->success) {
        RCLCPP_WARN(
          logger_, "Failed to select planner '%s': %s", planner.c_str(),
          response->message.c_str());
      }
    });
}

LaneChangeRequestResult ManualLaneChangeHandler::process_lane_change_request(
  const int64_t ego_lanelet_id, const SetPreferredLane::Request::SharedPtr req)
{
  const DIRECTION override_direction =
    req->lane_change_direction == SetPreferredLane::Request::LEFT    ? DIRECTION::MANUAL_LEFT
    : req->lane_change_direction == SetPreferredLane::Request::RIGHT ? DIRECTION::MANUAL_RIGHT
                                                                     : DIRECTION::AUTO;
  if (override_direction == DIRECTION::AUTO) {
    // Outside the original route area / past the original goal is handled by a reroute in
    // set_preferred_lane() before reaching here.
    // AUTO ends turn/lane overrides and stops the turn-driven corridor/DA extension.
    shift_number_ = 0;
    publish_shift_number();
    clear_turn_preference();

    return {
      {}, {}, true, "Manual lane selection to AUTO is commanded and executed successfully."};
  }

  if (!current_route_ || current_route_->segments.empty()) {
    return {
      {},
      {},
      false,
      "Manual lane selection to " + direction_to_string(override_direction) +
        std::string(" is commanded but canceled due to no current route available.")};
  }

  const auto not_possible = [&](const std::string & reason) -> LaneChangeRequestResult {
    return {
      {},
      {},
      false,
      std::string("Manual lane selection to ") + direction_to_string(override_direction) +
        " is not possible for the current preferred primitive configuration (" + reason + ")."};
  };

  LaneletRoute route = *current_route_;

  // Outside the route area the map-closest lanelet differs from the closest-within-route one.
  // Injecting map ego into the within-route segment would merge longitudinally foreign lanes
  // into one lateral slice and make LEFT/RIGHT a no-op.
  lanelet::ConstLanelet within_ll;
  const bool has_within =
    route_handler_.getClosestLaneletWithinRoute(odometry_->pose.pose, &within_ll);
  const bool ego_outside_corridor =
    has_within && static_cast<int64_t>(within_ll.id()) != ego_lanelet_id;

  // Near/past the goal the route area ends ahead of (or behind) the vehicle, which collapses
  // the trajectory and lane change path. Use the same horizon as the corridor rebuild.
  bool past_goal = false;
  bool near_goal = false;
  bool near_route_end = false;
  double remaining_corridor = 0.0;
  {
    const auto preferred_lls =
      collect_preferred_lanelets(route, route_handler_.getLaneletMapPtr());
    if (!preferred_lls.empty()) {
      const double ego_s =
        lanelet::utils::getArcCoordinates(preferred_lls, odometry_->pose.pose).length;
      const double goal_s =
        lanelet::utils::getArcCoordinates(preferred_lls, route.goal_pose).length;
      past_goal = ego_s > goal_s + 1.0;
      near_goal = !past_goal && (goal_s - ego_s) <= corridor_forward_length_;
      remaining_corridor = remaining_length_to_route_end(preferred_lls, odometry_->pose.pose);
    }
    for (size_t i = 0; i < route.segments.size(); ++i) {
      const auto & seg = route.segments[i];
      const bool has_ego =
        seg.preferred_primitive.id == ego_lanelet_id ||
        std::any_of(seg.primitives.begin(), seg.primitives.end(), [&](const auto & p) {
          return p.id == ego_lanelet_id;
        });
      if (has_ego) {
        near_route_end = (route.segments.size() - i) <= 5;
        break;
      }
    }
  }

  // route.goal_pose stays fixed after corridor extension, so past_goal / near_goal remain true
  // even when the corridor already extends far ahead. Re-extend when the remaining corridor is
  // shorter than the rebuild horizon.
  //
  // When DA keep is already active and the corridor was previously shortened (realign/turn
  // rebuild ~forward_length), a later LEFT/RIGHT must rebuild again. The old rule used
  // refresh_margin while shift!=0 and skipped at remaining≈465 (log: need_longitudinal_extension
  // false after DA extend → LC → no extend).
  const bool keep_da_active = should_keep_corridor_extension();
  const bool already_short_corridor =
    remaining_corridor < corridor_forward_length_ * 1.5;
  const bool need_longitudinal_extension =
    remaining_corridor < corridor_forward_length_ ||
    (keep_da_active && already_short_corridor) ||
    ((past_goal || near_goal || near_route_end) &&
     remaining_corridor < corridor_forward_length_);

  // Always seed the corridor from the current lane. Seeding from a drifted preferred lane
  // rebuilds DA around a parallel lane and keeps preferred misaligned with ego.
  const int64_t corridor_seed_id = ego_lanelet_id;


  bool rebuilt_corridor_from_ego = false;
  const bool need_corridor_rebuild = ego_outside_corridor || need_longitudinal_extension;
  if (need_corridor_rebuild && route.segments.size() >= 2) {
    rebuilt_corridor_from_ego = rebuild_route_corridor_from_ego(route, corridor_seed_id) > 0;
  }

  const auto final_iter = std::prev(route.segments.end());
  auto start_iter = final_iter;

  const auto segment_contains_id = [](const LaneletSegment & seg, const int64_t id) {
    return std::any_of(
      seg.primitives.begin(), seg.primitives.end(),
      [id](const autoware_planning_msgs::msg::LaneletPrimitive & p) { return p.id == id; });
  };

  const auto find_start = [&](const int64_t id) {
    for (auto iter = route.segments.begin(); iter != route.segments.end(); ++iter) {
      if (segment_contains_id(*iter, id)) {
        return iter;
      }
    }
    return final_iter;
  };

  bool start_from_existing_ego_seg = false;
  if (rebuilt_corridor_from_ego) {
    start_iter = route.segments.begin();
  } else if (ego_outside_corridor) {
    // Prefer a segment that already lists map ego (extended route area).
    for (auto iter = route.segments.begin(); iter != route.segments.end(); ++iter) {
      if (segment_contains_id(*iter, ego_lanelet_id)) {
        start_iter = iter;
        start_from_existing_ego_seg = true;
        break;
      }
    }
    if (!start_from_existing_ego_seg) {
      start_iter = find_start(within_ll.id());
    }
  } else {
    if (has_within) {
      start_iter = find_start(within_ll.id());
    }
    if (start_iter == final_iter) {
      start_iter = find_start(ego_lanelet_id);
    }
  }

  if (start_iter->preferred_primitive.primitive_type == "area") {
    return not_possible("ego segment is an area");
  }

  {
    auto & ego_seg = *start_iter;
    const bool ego_in_seg = segment_contains_id(ego_seg, ego_lanelet_id);
    if (!ego_in_seg && lanelet_exists(ego_lanelet_id)) {
      if (ego_outside_corridor) {
        // Rebuild the lateral slice around map ego; drop within-route-only primitives.
        ego_seg.preferred_primitive.id = ego_lanelet_id;
        ego_seg.preferred_primitive.primitive_type = "lane";
        ego_seg.primitives.clear();
        ego_seg.primitives.push_back(ego_seg.preferred_primitive);
      } else {
        autoware_planning_msgs::msg::LaneletPrimitive ego_prim;
        ego_prim.id = ego_lanelet_id;
        ego_prim.primitive_type = "lane";
        ego_seg.primitives.push_back(ego_prim);
      }
    } else if (ego_outside_corridor && ego_in_seg) {
      // Ego is already in the (extended) segment, but the slice may still mix within-route lanes.
      ego_seg.preferred_primitive.id = ego_lanelet_id;
      ego_seg.preferred_primitive.primitive_type = "lane";
      ego_seg.primitives.clear();
      ego_seg.primitives.push_back(ego_seg.preferred_primitive);
    }
  }

  // Expand from the ego segment so map ego enters the lateral slice, then re-find start.
  expand_segments_unique(
    route.segments, static_cast<size_t>(std::distance(route.segments.begin(), start_iter)));
  {
    const auto map_start = find_start(ego_lanelet_id);
    if (map_start != final_iter) {
      start_iter = map_start;
    }
  }

  // Same restriction as the original handler: no shift right before a turning lane.
  if (turn_return_reject_when_next_is_turn_ && start_iter != final_iter) {
    const auto & next_preferred = std::next(start_iter)->preferred_primitive;
    if (
      next_preferred.primitive_type != "area" && lanelet_exists(next_preferred.id) &&
      is_turn_lanelet(get_lanelet_by_id(next_preferred.id))) {
      RCLCPP_INFO_STREAM(
        logger_, "Cannot shift on the current segment (ID: "
                   << start_iter->preferred_primitive.id << "): next segment is a turn lane.");
      return not_possible("next segment is a turn lane");
    }
  }

  bool route_updated = false;
  int64_t ego_new_preferred_id = -1;

  // --- Ego segment: lateral shift of preferred ---
  {
    auto & current_segment = *start_iter;
    const int64_t ego_old_preferred_id = current_segment.preferred_primitive.id;
    RCLCPP_INFO_STREAM(
      logger_,
      "Current segment preferred primitive ID: " << current_segment.preferred_primitive.id);

    auto find_primitive_index = [&](const int64_t id) -> std::optional<std::size_t> {
      for (std::size_t i = 0; i < current_segment.primitives.size(); ++i) {
        if (current_segment.primitives[i].id == id) {
          return i;
        }
      }
      return std::nullopt;
    };

    const auto preferred_index_opt = find_primitive_index(current_segment.preferred_primitive.id);
    if (!preferred_index_opt) {
      throw std::runtime_error(
        "ManualLaneChangeHandler: Preferred primitive not found in current segment.");
    }
    std::size_t preferred_index = *preferred_index_opt;
    std::size_t ego_index = find_primitive_index(ego_lanelet_id).value_or(preferred_index);

    auto inject_and_index = [&](const lanelet::ConstLanelet & ll) -> std::size_t {
      if (auto idx = find_primitive_index(ll.id())) {
        return *idx;
      }
      autoware_planning_msgs::msg::LaneletPrimitive p;
      p.id = ll.id();
      p.primitive_type = "lane";
      current_segment.primitives.push_back(p);
      current_segment.primitives = sort_primitives_left_to_right(
        route_handler_, current_segment.preferred_primitive, current_segment.primitives);
      // preferred / ego indices may move after sort
      if (auto pit = find_primitive_index(current_segment.preferred_primitive.id)) {
        preferred_index = *pit;
      }
      if (auto eit = find_primitive_index(ego_lanelet_id)) {
        ego_index = *eit;
      }
      return find_primitive_index(ll.id()).value_or(current_segment.primitives.size() - 1);
    };

    const bool want_left = (override_direction == DIRECTION::MANUAL_LEFT);
    const bool want_right = (override_direction == DIRECTION::MANUAL_RIGHT);

    auto map_neighbor_of = [&](const int64_t id) -> std::optional<lanelet::ConstLanelet> {
      if (!lanelet_exists(id)) {
        return std::nullopt;
      }
      const auto ll = get_lanelet_by_id(id);
      if (want_left) {
        return route_handler_.getLeftLanelet(ll, true, true);
      }
      if (want_right) {
        return route_handler_.getRightLanelet(ll, true, true);
      }
      return std::nullopt;
    };

    // Target selection order:
    // 1) preferred's map neighbor (step 1 lane from the active target lane)
    // 2) ego's map neighbor in the requested direction (if different from preferred)
    // 3) segment-index fallback around preferred / ego
    std::optional<std::size_t> target_index = std::nullopt;
    if (const auto pref_nb = map_neighbor_of(current_segment.preferred_primitive.id)) {
      if (pref_nb->id() != current_segment.preferred_primitive.id) {
        target_index = inject_and_index(*pref_nb);
      }
    }
    if (!target_index) {
      if (const auto ego_nb = map_neighbor_of(ego_lanelet_id)) {
        if (ego_nb->id() != current_segment.preferred_primitive.id) {
          target_index = inject_and_index(*ego_nb);
        }
      }
    }
    if (!target_index) {
      if (want_left) {
        if (preferred_index > 0) {
          target_index = preferred_index - 1;
        } else if (
          ego_index > 0 &&
          current_segment.primitives[ego_index - 1].id != current_segment.preferred_primitive.id) {
          target_index = ego_index - 1;
        }
      } else if (want_right) {
        if (preferred_index + 1 < current_segment.primitives.size()) {
          target_index = preferred_index + 1;
        } else if (
          ego_index + 1 < current_segment.primitives.size() &&
          current_segment.primitives[ego_index + 1].id != current_segment.preferred_primitive.id) {
          target_index = ego_index + 1;
        }
      }
    }

    if (!target_index) {
      RCLCPP_INFO_STREAM(
        logger_, "Cannot shift preferred on start segment (ID: "
                   << current_segment.preferred_primitive.id << "), ego_idx=" << ego_index
                   << " pref_idx=" << preferred_index
                   << " n_prim=" << current_segment.primitives.size());
    } else {
      const auto target = current_segment.primitives.at(*target_index);
      if (target.id != current_segment.preferred_primitive.id) {
        route_updated = true;
        current_segment.preferred_primitive = target;
        ego_new_preferred_id = target.id;
        RCLCPP_INFO_STREAM(
          logger_, "Shifted preferred from " << ego_old_preferred_id << " to "
                                             << ego_new_preferred_id << " (ego_idx=" << ego_index
                                             << " pref_idx=" << preferred_index
                                             << " target_idx=" << *target_index << ")");
      } else {
        RCLCPP_INFO_STREAM(
          logger_, "Preferred already at target ID " << target.id << "; no-op shift rejected.");
      }
    }
  }

  if (!route_updated) {
    return not_possible("no lane in the requested direction");
  }

  // --- Propagate the new preferred forward along map following. ---
  // Match already-present primitives first (BFS); otherwise inject the one-step following of
  // the cursor only when that ID is unused in any other segment (looped route otherwise).
  auto turn_iter = route.segments.end();
  {
    std::unordered_set<int64_t> used_ids_prop;
    for (const auto & seg : route.segments) {
      for (const auto & p : seg.primitives) {
        used_ids_prop.insert(p.id);
      }
    }

    int64_t cursor_id = ego_new_preferred_id;
    for (auto iter = std::next(start_iter); iter != route.segments.end(); ++iter) {
      auto & seg = *iter;
      if (seg.preferred_primitive.primitive_type == "area") {
        break;
      }

      std::optional<int64_t> match_id;
      bool match_injected = false;
      {
        std::deque<int64_t> q;
        std::unordered_set<int64_t> visited;
        q.push_back(cursor_id);
        visited.insert(cursor_id);
        size_t steps = 0;
        constexpr size_t k_max_steps = 64;
        while (!q.empty() && steps < k_max_steps) {
          const int64_t id = q.front();
          q.pop_front();
          ++steps;
          if (segment_contains_id(seg, id)) {
            match_id = id;
            break;
          }
          if (!lanelet_exists(id)) {
            continue;
          }
          for (const auto & foll : route_handler_.getNextLanelets(get_lanelet_by_id(id))) {
            if (visited.insert(foll.id()).second) {
              q.push_back(foll.id());
            }
          }
        }
      }

      if (!match_id && lanelet_exists(cursor_id)) {
        for (const auto & foll : route_handler_.getNextLanelets(get_lanelet_by_id(cursor_id))) {
          const int64_t fid = foll.id();
          if (segment_contains_id(seg, fid)) {
            match_id = fid;
            break;
          }
          if (used_ids_prop.count(fid) != 0) {
            continue;
          }
          autoware_planning_msgs::msg::LaneletPrimitive p;
          p.id = fid;
          p.primitive_type = "lane";
          seg.primitives.push_back(p);
          used_ids_prop.insert(fid);
          match_id = fid;
          match_injected = true;
          break;
        }
      }

      // Lateral fallback within existing primitives only.
      if (!match_id) {
        auto pref_it = std::find_if(
          seg.primitives.begin(), seg.primitives.end(),
          [&](const auto & p) { return p.id == seg.preferred_primitive.id; });
        if (pref_it != seg.primitives.end()) {
          const std::size_t idx =
            static_cast<std::size_t>(std::distance(seg.primitives.begin(), pref_it));
          if (override_direction == DIRECTION::MANUAL_LEFT && idx > 0) {
            match_id = seg.primitives.at(idx - 1).id;
          } else if (
            override_direction == DIRECTION::MANUAL_RIGHT && idx + 1 < seg.primitives.size()) {
            match_id = seg.primitives.at(idx + 1).id;
          }
        }
      }

      if (!match_id) {
        continue;
      }

      // Keep the route through intersections: never shift onto / away from a turning lane.
      const bool current_is_turn =
        lanelet_exists(seg.preferred_primitive.id) &&
        is_turn_lanelet(get_lanelet_by_id(seg.preferred_primitive.id));
      const bool match_is_turn =
        lanelet_exists(*match_id) && is_turn_lanelet(get_lanelet_by_id(*match_id));
      if (seg.preferred_primitive.id != *match_id && (current_is_turn || match_is_turn)) {
        RCLCPP_INFO_STREAM(
          logger_, "Stopped preferred propagation at turn lane (segment preferred ID: "
                     << seg.preferred_primitive.id << ", candidate ID: " << *match_id << ")");
        // A non-adjacent follower left in the turn segment becomes a dead-end route lanelet: the
        // lane change module then finds no lateral path from it to the preferred lane.
        if (match_injected) {
          seg.primitives.erase(
            std::remove_if(
              seg.primitives.begin(), seg.primitives.end(),
              [&](const auto & p) { return p.id == *match_id; }),
            seg.primitives.end());
          used_ids_prop.erase(*match_id);
        }
        turn_iter = iter;
        break;
      }

      if (seg.preferred_primitive.id != *match_id) {
        autoware_planning_msgs::msg::LaneletPrimitive pref;
        pref.id = *match_id;
        pref.primitive_type = "lane";
        seg.preferred_primitive = pref;
        RCLCPP_INFO_STREAM(
          logger_, "Propagated preferred corridor to segment preferred ID: " << *match_id);
      }
      cursor_id = *match_id;
    }
  }

  // The shifted lane does not lead into the turn lane: keep the shift up to the intersection and
  // return the preferred to the lane that enters the turn lane in the segment before it, so the
  // preferred chain stays connected (the behavior planner changes lanes back there).
  if (turn_iter != route.segments.end()) {
    const auto prev_iter = std::prev(turn_iter);
    const int64_t turn_preferred_id = turn_iter->preferred_primitive.id;
    const auto leads_to_turn = [&](const int64_t id) {
      if (!lanelet_exists(id)) {
        return false;
      }
      const auto nexts = route_handler_.getNextLanelets(get_lanelet_by_id(id));
      return std::any_of(nexts.begin(), nexts.end(), [&](const lanelet::ConstLanelet & ll) {
        return ll.id() == turn_preferred_id;
      });
    };

    if (!leads_to_turn(prev_iter->preferred_primitive.id)) {
      if (prev_iter == start_iter) {
        return not_possible("next segment is a turn lane");
      }
      if (!turn_return_enable_) {
        RCLCPP_INFO_STREAM(
          logger_, "Shifted lane does not lead to turn lane " << turn_preferred_id
                                                              << " and turn return is disabled.");
        return not_possible("shifted lane does not lead to the turn lane");
      }

      const auto lanelet_length = [&](const int64_t id) {
        return lanelet_exists(id)
                 ? static_cast<double>(lanelet::geometry::length2d(get_lanelet_by_id(id)))
                 : 0.0;
      };
      double distance_to_turn = 0.0;
      if (odometry_ && lanelet_exists(ego_lanelet_id)) {
        const lanelet::ConstLanelets ego_lls{get_lanelet_by_id(ego_lanelet_id)};
        distance_to_turn =
          lanelet_length(ego_lanelet_id) -
          lanelet::utils::getArcCoordinates(ego_lls, odometry_->pose.pose).length;
      }
      for (auto iter = std::next(start_iter); iter != turn_iter; ++iter) {
        distance_to_turn += lanelet_length(iter->preferred_primitive.id);
      }
      if (distance_to_turn < turn_return_min_distance_to_turn_) {
        RCLCPP_INFO_STREAM(
          logger_, "Too close to turn lane " << turn_preferred_id << ": " << distance_to_turn
                                             << " m < " << turn_return_min_distance_to_turn_
                                             << " m.");
        return not_possible("too close to the turn lane");
      }

      std::unordered_set<int64_t> baseline_preferred_ids;
      if (baseline_route_) {
        for (const auto & seg : baseline_route_->segments) {
          baseline_preferred_ids.insert(seg.preferred_primitive.id);
        }
      }
      const auto pick_return_primitive = [&](const LaneletSegment & seg, const int64_t target_id)
        -> std::optional<autoware_planning_msgs::msg::LaneletPrimitive> {
        std::optional<autoware_planning_msgs::msg::LaneletPrimitive> picked;
        for (const auto & p : seg.primitives) {
          if (p.primitive_type == "area" || !lanelet_exists(p.id)) {
            continue;
          }
          const auto nexts = route_handler_.getNextLanelets(get_lanelet_by_id(p.id));
          const bool leads = std::any_of(nexts.begin(), nexts.end(), [&](const auto & ll) {
            return ll.id() == target_id;
          });
          if (!leads) {
            continue;
          }
          if (!picked || baseline_preferred_ids.count(p.id) != 0) {
            picked = p;
          }
          if (baseline_preferred_ids.count(p.id) != 0) {
            break;
          }
        }
        return picked;
      };

      // Walk back from the segment before the turn so the behavior planner has enough length
      // to change lanes back; the ego segment keeps the requested lane.
      std::vector<std::pair<std::vector<LaneletSegment>::iterator, LaneletPrimitive>> chain;
      double return_length = 0.0;
      int64_t target_id = turn_preferred_id;
      for (auto iter = prev_iter; iter != start_iter; --iter) {
        const auto picked = pick_return_primitive(*iter, target_id);
        if (!picked) {
          break;
        }
        chain.emplace_back(iter, *picked);
        return_length += lanelet_length(picked->id);
        target_id = picked->id;
        if (return_length >= turn_return_min_return_length_) {
          break;
        }
      }
      if (chain.empty()) {
        return not_possible("cannot return to the turn lane before the intersection");
      }
      if (return_length < turn_return_min_return_length_) {
        RCLCPP_INFO_STREAM(
          logger_, "Not enough length to return before turn lane "
                     << turn_preferred_id << ": " << return_length << " m < "
                     << turn_return_min_return_length_ << " m.");
        return not_possible("not enough length to return before the turn lane");
      }
      for (auto & [iter, primitive] : chain) {
        iter->preferred_primitive = primitive;
      }
      RCLCPP_INFO_STREAM(
        logger_, "Returned preferred to " << chain.back().second.id << ".." << chain.front().second.id
                                          << " (length " << return_length << " m) before turn lane "
                                          << turn_preferred_id);
    }
  }

  // After preferred moves, refill primitives so the route area follows the new preferred.
  const size_t expand_from =
    static_cast<size_t>(std::distance(route.segments.begin(), start_iter));
  expand_segments_unique(route.segments, expand_from);

  if (is_looped_with_log(route.segments)) {
    for (size_t i = expand_from; i < route.segments.size(); ++i) {
      auto & seg = route.segments[i];
      seg.primitives.clear();
      seg.primitives.push_back(seg.preferred_primitive);
    }
    if (is_looped_with_log(route.segments)) {
      std::unordered_set<int64_t> seen_preferred;
      std::vector<LaneletSegment> deduped;
      deduped.reserve(route.segments.size());
      for (const auto & seg : route.segments) {
        if (!seen_preferred.insert(seg.preferred_primitive.id).second) {
          break;
        }
        deduped.push_back(seg);
      }
      if (deduped.size() < 2 || is_looped_with_log(deduped)) {
        return not_possible("extended route area would be looped");
      }
      route.segments = std::move(deduped);
    }
  }

  shift_number_ += (override_direction == DIRECTION::MANUAL_LEFT) ? -1 : 1;
  publish_shift_number();

  std::vector<LaneletPrimitive> preferred_primitives;
  preferred_primitives.reserve(route.segments.size());
  std::transform(
    route.segments.begin(), route.segments.end(), std::back_inserter(preferred_primitives),
    [](const auto & segment) { return segment.preferred_primitive; });

  return {
    preferred_primitives, route.segments, true,
    std::string("Manual lane selection to ") + direction_to_string(override_direction) +
      std::string(" is commanded and executed successfully.")};
}

}  // namespace autoware::manual_lane_change_handler

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::manual_lane_change_handler::ManualLaneChangeHandler)
