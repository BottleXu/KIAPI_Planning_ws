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

#include "planner_selector_panel.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>

#include <memory>
#include <string>

namespace autoware_planner_selector_rviz_plugin
{
using SelectPlanner = autoware_planner_selector::srv::SelectPlanner;

namespace
{
constexpr const char * k_service_name = "/planning/planner_selector/select_planner";
constexpr const char * k_selected_topic = "/planning/planner_selector/output/selected_planner";

}  // namespace

PlannerSelectorPanel::PlannerSelectorPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout;

  auto * button_layout = new QHBoxLayout;
  behavior_button_ = new QPushButton("Behavior");
  diffusion_button_ = new QPushButton("Diffusion");
  button_layout->addWidget(behavior_button_);
  button_layout->addWidget(diffusion_button_);
  layout->addLayout(button_layout);

  status_label_ = new QLabel("Waiting for RViz ROS context...");
  layout->addWidget(status_label_);
  setLayout(layout);

  connect(behavior_button_, &QPushButton::clicked, this, &PlannerSelectorPanel::onBehaviorClicked);
  connect(diffusion_button_, &QPushButton::clicked, this, &PlannerSelectorPanel::onDiffusionClicked);

  behavior_button_->setEnabled(false);
  diffusion_button_->setEnabled(false);
}

void PlannerSelectorPanel::onInitialize()
{
  auto * context = this->getDisplayContext();
  if (!context) {
    status_label_->setText("Error: DisplayContext is null");
    return;
  }

  auto node_abstraction = context->getRosNodeAbstraction().lock();
  if (!node_abstraction) {
    status_label_->setText("Error: RosNodeAbstraction expired");
    return;
  }

  raw_node_ = node_abstraction->get_raw_node();
  if (!raw_node_) {
    status_label_->setText("Error: raw ROS node is null");
    return;
  }

  try {
    client_ = raw_node_->create_client<SelectPlanner>(k_service_name);
    sub_selected_planner_ = raw_node_->create_subscription<std_msgs::msg::String>(
      k_selected_topic, rclcpp::QoS{1}.transient_local(),
      std::bind(&PlannerSelectorPanel::onSelectedPlanner, this, std::placeholders::_1));
  } catch (const std::exception & e) {
    status_label_->setText(QString("Error creating client: %1").arg(e.what()));
    return;
  }

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &PlannerSelectorPanel::onTimer);
  timer_->start(200);

  updateServiceStatus();
}

void PlannerSelectorPanel::onBehaviorClicked()
{
  sendSelectRequest("behavior");
}

void PlannerSelectorPanel::onDiffusionClicked()
{
  sendSelectRequest("diffusion");
}

void PlannerSelectorPanel::sendSelectRequest(const std::string & planner)
{
  if (!client_ || !client_->service_is_ready()) {
    status_label_->setText(
      "Service unavailable. Launch with planning_setting:=dual_planner");
    return;
  }

  auto request = std::make_shared<SelectPlanner::Request>();
  request->planner = planner;

  client_->async_send_request(
    request, [this, planner](rclcpp::Client<SelectPlanner>::SharedFuture response) {
      const auto res = response.get();
      QMetaObject::invokeMethod(
        this,
        [this, res, planner]() {
          if (!res->success) {
            status_label_->setText(
              QString("Failed: %1").arg(QString::fromStdString(res->message)));
            return;
          }
          current_planner_ = res->current_planner;
          updateButtonStyles(current_planner_);
          status_label_->setText(
            QString("Selected: %1").arg(QString::fromStdString(current_planner_)));
        },
        Qt::QueuedConnection);
    });
}

void PlannerSelectorPanel::updateButtonStyles(const std::string & selected)
{
  const QString selected_style = "font-weight: bold;";
  const QString normal_style = "";
  behavior_button_->setStyleSheet(selected == "behavior" ? selected_style : normal_style);
  diffusion_button_->setStyleSheet(selected == "diffusion" ? selected_style : normal_style);
}

void PlannerSelectorPanel::onSelectedPlanner(const std_msgs::msg::String::ConstSharedPtr msg)
{
  current_planner_ = msg->data;
  // Qt widgets must be touched on the GUI thread.
  QMetaObject::invokeMethod(
    this,
    [this, planner = msg->data]() {
      updateButtonStyles(planner);
      if (service_ready_) {
        status_label_->setText(QString("Selected: %1").arg(QString::fromStdString(planner)));
      }
    },
    Qt::QueuedConnection);
}

void PlannerSelectorPanel::updateServiceStatus()
{
  if (!client_) {
    return;
  }

  const bool ready = client_->service_is_ready();
  behavior_button_->setEnabled(ready);
  diffusion_button_->setEnabled(ready);

  // First call must update UI even when ready==false==service_ready_.
  if (ready == service_ready_ && status_synced_) {
    return;
  }
  service_ready_ = ready;
  status_synced_ = true;

  if (ready) {
    if (current_planner_.empty()) {
      status_label_->setText("Service ready. Select a planner.");
    } else {
      status_label_->setText(QString("Selected: %1").arg(QString::fromStdString(current_planner_)));
    }
  } else {
    status_label_->setText(
      "Waiting for service (need planning_setting:=dual_planner)");
  }
}

void PlannerSelectorPanel::onTimer()
{
  updateServiceStatus();
}

}  // namespace autoware_planner_selector_rviz_plugin

PLUGINLIB_EXPORT_CLASS(
  autoware_planner_selector_rviz_plugin::PlannerSelectorPanel, rviz_common::Panel)
