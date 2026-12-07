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

#ifndef AUTOWARE_PLANNER_SELECTOR_RVIZ_PLUGIN__PLANNER_SELECTOR_PANEL_HPP_
#define AUTOWARE_PLANNER_SELECTOR_RVIZ_PLUGIN__PLANNER_SELECTOR_PANEL_HPP_

#include <QHBoxLayout>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

#include <autoware_planner_selector/srv/select_planner.hpp>
#include <std_msgs/msg/string.hpp>

#include <memory>
#include <string>

namespace autoware_planner_selector_rviz_plugin
{
class PlannerSelectorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit PlannerSelectorPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void onBehaviorClicked();
  void onDiffusionClicked();
  void onTimer();

private:
  void sendSelectRequest(const std::string & planner);
  void updateButtonStyles(const std::string & selected);
  void onSelectedPlanner(const std_msgs::msg::String::ConstSharedPtr msg);
  void updateServiceStatus();

  QPushButton * behavior_button_{nullptr};
  QPushButton * diffusion_button_{nullptr};
  QLabel * status_label_{nullptr};
  QTimer * timer_{nullptr};

  rclcpp::Node::SharedPtr raw_node_;
  rclcpp::Client<autoware_planner_selector::srv::SelectPlanner>::SharedPtr client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_selected_planner_;
  std::string current_planner_;
  bool service_ready_{false};
  bool status_synced_{false};
};

}  // namespace autoware_planner_selector_rviz_plugin

#endif  // AUTOWARE_PLANNER_SELECTOR_RVIZ_PLUGIN__PLANNER_SELECTOR_PANEL_HPP_
