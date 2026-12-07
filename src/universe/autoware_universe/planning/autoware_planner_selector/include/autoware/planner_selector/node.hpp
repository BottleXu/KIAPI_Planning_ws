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

#ifndef AUTOWARE__PLANNER_SELECTOR__NODE_HPP_
#define AUTOWARE__PLANNER_SELECTOR__NODE_HPP_

#include "autoware_planner_selector/srv/select_planner.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <std_msgs/msg/string.hpp>

#include <mutex>
#include <string>

namespace autoware::planner_selector
{
class PlannerSelectorNode : public rclcpp::Node
{
public:
  explicit PlannerSelectorNode(const rclcpp::NodeOptions & node_options);

private:
  using Trajectory = autoware_planning_msgs::msg::Trajectory;
  using TurnIndicatorsCommand = autoware_vehicle_msgs::msg::TurnIndicatorsCommand;
  using SelectPlanner = autoware_planner_selector::srv::SelectPlanner;

  void onBehaviorTrajectory(const Trajectory::ConstSharedPtr msg);
  void onDiffusionTrajectory(const Trajectory::ConstSharedPtr msg);
  void onBehaviorTurnIndicators(const TurnIndicatorsCommand::ConstSharedPtr msg);
  void onDiffusionTurnIndicators(const TurnIndicatorsCommand::ConstSharedPtr msg);
  void onSelectPlanner(
    const SelectPlanner::Request::SharedPtr request,
    const SelectPlanner::Response::SharedPtr response);
  void onTimer();

  void publishSelectedOutputs();
  void publishSelectedPlanner();
  bool isValidPlanner(const std::string & planner) const;
  bool isTrajectoryFresh(const Trajectory::ConstSharedPtr & traj) const;
  Trajectory::ConstSharedPtr getSelectedTrajectory() const;
  TurnIndicatorsCommand::ConstSharedPtr getSelectedTurnIndicators() const;

  rclcpp::Subscription<Trajectory>::SharedPtr sub_behavior_trajectory_;
  rclcpp::Subscription<Trajectory>::SharedPtr sub_diffusion_trajectory_;
  rclcpp::Subscription<TurnIndicatorsCommand>::SharedPtr sub_behavior_turn_indicators_;
  rclcpp::Subscription<TurnIndicatorsCommand>::SharedPtr sub_diffusion_turn_indicators_;

  rclcpp::Publisher<Trajectory>::SharedPtr pub_trajectory_;
  rclcpp::Publisher<TurnIndicatorsCommand>::SharedPtr pub_turn_indicators_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_selected_planner_;

  rclcpp::Service<SelectPlanner>::SharedPtr srv_select_planner_;
  rclcpp::TimerBase::SharedPtr timer_;

  mutable std::mutex mutex_;
  Trajectory::ConstSharedPtr behavior_trajectory_;
  Trajectory::ConstSharedPtr diffusion_trajectory_;
  TurnIndicatorsCommand::ConstSharedPtr behavior_turn_indicators_;
  TurnIndicatorsCommand::ConstSharedPtr diffusion_turn_indicators_;

  std::string current_planner_;
  double max_trajectory_age_sec_;
};

}  // namespace autoware::planner_selector

#endif  // AUTOWARE__PLANNER_SELECTOR__NODE_HPP_
