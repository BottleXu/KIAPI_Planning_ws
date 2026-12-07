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

#include "autoware/planner_selector/node.hpp"

#include <memory>
#include <string>
#include <utility>

namespace autoware::planner_selector
{
namespace
{
constexpr const char * k_behavior = "behavior";
constexpr const char * k_diffusion = "diffusion";
}  // namespace

PlannerSelectorNode::PlannerSelectorNode(const rclcpp::NodeOptions & node_options)
: Node("planner_selector", node_options)
{
  const double update_rate = declare_parameter<double>("update_rate");
  max_trajectory_age_sec_ = declare_parameter<double>("max_trajectory_age_sec");
  current_planner_ = declare_parameter<std::string>("default_planner");

  if (!isValidPlanner(current_planner_)) {
    RCLCPP_WARN(
      get_logger(), "Invalid default_planner '%s', falling back to '%s'", current_planner_.c_str(),
      k_behavior);
    current_planner_ = k_behavior;
  }

  sub_behavior_trajectory_ = create_subscription<Trajectory>(
    "input/behavior/trajectory", rclcpp::QoS{1},
    std::bind(&PlannerSelectorNode::onBehaviorTrajectory, this, std::placeholders::_1));
  sub_diffusion_trajectory_ = create_subscription<Trajectory>(
    "input/diffusion/trajectory", rclcpp::QoS{1},
    std::bind(&PlannerSelectorNode::onDiffusionTrajectory, this, std::placeholders::_1));
  sub_behavior_turn_indicators_ = create_subscription<TurnIndicatorsCommand>(
    "input/behavior/turn_indicators", rclcpp::QoS{1},
    std::bind(&PlannerSelectorNode::onBehaviorTurnIndicators, this, std::placeholders::_1));
  sub_diffusion_turn_indicators_ = create_subscription<TurnIndicatorsCommand>(
    "input/diffusion/turn_indicators", rclcpp::QoS{1},
    std::bind(&PlannerSelectorNode::onDiffusionTurnIndicators, this, std::placeholders::_1));

  pub_trajectory_ = create_publisher<Trajectory>("output/trajectory", rclcpp::QoS{1});
  pub_turn_indicators_ =
    create_publisher<TurnIndicatorsCommand>("output/turn_indicators", rclcpp::QoS{1});
  pub_selected_planner_ =
    create_publisher<std_msgs::msg::String>("output/selected_planner", rclcpp::QoS{1}.transient_local());

  // Private name (~/) -> /<ns>/<node>/select_planner (e.g. /planning/planner_selector/select_planner)
  srv_select_planner_ = create_service<SelectPlanner>(
    "~/select_planner", std::bind(
                          &PlannerSelectorNode::onSelectPlanner, this, std::placeholders::_1,
                          std::placeholders::_2));

  const auto period = rclcpp::Rate(update_rate).period();
  timer_ = rclcpp::create_timer(
    this, get_clock(), period, std::bind(&PlannerSelectorNode::onTimer, this));

  publishSelectedPlanner();
  RCLCPP_INFO(
    get_logger(), "Planner selector started with planner='%s' (service=~/select_planner)",
    current_planner_.c_str());
}

void PlannerSelectorNode::onBehaviorTrajectory(const Trajectory::ConstSharedPtr msg)
{
  bool should_publish = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    behavior_trajectory_ = msg;
    should_publish = (current_planner_ == k_behavior);
  }
  if (should_publish) {
    publishSelectedOutputs();
  }
}

void PlannerSelectorNode::onDiffusionTrajectory(const Trajectory::ConstSharedPtr msg)
{
  bool should_publish = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    diffusion_trajectory_ = msg;
    should_publish = (current_planner_ == k_diffusion);
  }
  if (should_publish) {
    publishSelectedOutputs();
  }
}

void PlannerSelectorNode::onBehaviorTurnIndicators(const TurnIndicatorsCommand::ConstSharedPtr msg)
{
  bool should_publish = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    behavior_turn_indicators_ = msg;
    should_publish = (current_planner_ == k_behavior);
  }
  if (should_publish) {
    publishSelectedOutputs();
  }
}

void PlannerSelectorNode::onDiffusionTurnIndicators(
  const TurnIndicatorsCommand::ConstSharedPtr msg)
{
  bool should_publish = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    diffusion_turn_indicators_ = msg;
    should_publish = (current_planner_ == k_diffusion);
  }
  if (should_publish) {
    publishSelectedOutputs();
  }
}

void PlannerSelectorNode::onSelectPlanner(
  const SelectPlanner::Request::SharedPtr request, const SelectPlanner::Response::SharedPtr response)
{
  if (!isValidPlanner(request->planner)) {
    response->success = false;
    response->message = "Invalid planner. Use 'behavior' or 'diffusion'.";
    response->current_planner = current_planner_;
    return;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (current_planner_ != request->planner) {
      current_planner_ = request->planner;
      RCLCPP_INFO(get_logger(), "Switched planner to '%s'", current_planner_.c_str());
    }
    response->current_planner = current_planner_;
  }

  publishSelectedPlanner();
  publishSelectedOutputs();

  response->success = true;
  response->message = "Planner selected.";
}

void PlannerSelectorNode::onTimer()
{
  // Keep selected trajectory flowing; selected_planner is latched and published on change only.
  publishSelectedOutputs();
}

void PlannerSelectorNode::publishSelectedOutputs()
{
  Trajectory::ConstSharedPtr trajectory;
  TurnIndicatorsCommand::ConstSharedPtr turn_indicators;
  std::string planner;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    planner = current_planner_;
    trajectory = getSelectedTrajectory();
    turn_indicators = getSelectedTurnIndicators();
  }

  if (!trajectory) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "No trajectory available for selected planner '%s'", planner.c_str());
    return;
  }

  if (!isTrajectoryFresh(trajectory)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "Trajectory for planner '%s' is stale (age > %.2f s)", planner.c_str(),
      max_trajectory_age_sec_);
    return;
  }

  pub_trajectory_->publish(*trajectory);
  if (turn_indicators) {
    pub_turn_indicators_->publish(*turn_indicators);
  }
}

void PlannerSelectorNode::publishSelectedPlanner()
{
  std_msgs::msg::String msg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg.data = current_planner_;
  }
  pub_selected_planner_->publish(msg);
}

bool PlannerSelectorNode::isValidPlanner(const std::string & planner) const
{
  return planner == k_behavior || planner == k_diffusion;
}

bool PlannerSelectorNode::isTrajectoryFresh(const Trajectory::ConstSharedPtr & traj) const
{
  if (!traj) {
    return false;
  }
  const auto age = (now() - traj->header.stamp).seconds();
  return age <= max_trajectory_age_sec_;
}

PlannerSelectorNode::Trajectory::ConstSharedPtr PlannerSelectorNode::getSelectedTrajectory() const
{
  if (current_planner_ == k_diffusion) {
    return diffusion_trajectory_;
  }
  return behavior_trajectory_;
}

PlannerSelectorNode::TurnIndicatorsCommand::ConstSharedPtr
PlannerSelectorNode::getSelectedTurnIndicators() const
{
  if (current_planner_ == k_diffusion) {
    return diffusion_turn_indicators_;
  }
  return behavior_turn_indicators_;
}

}  // namespace autoware::planner_selector

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::planner_selector::PlannerSelectorNode)
