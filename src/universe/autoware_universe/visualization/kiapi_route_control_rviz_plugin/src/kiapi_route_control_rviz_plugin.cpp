// Copyright 2026 Autoware Foundation
#include "kiapi_route_control_rviz_plugin.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <memory>

PLUGINLIB_EXPORT_CLASS(
  kiapi_route_control_rviz_plugin::RouteControlPanel, rviz_common::Panel)

namespace kiapi_route_control_rviz_plugin
{

using tier4_external_api_msgs::srv::SetPreferredLane;
using tier4_external_api_msgs::srv::SetTurnPreference;

RouteControlPanel::RouteControlPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  auto * root = new QVBoxLayout;

  auto * turn_row = new QHBoxLayout;
  turn_left_button_ = new QPushButton("Turn ←");
  turn_straight_button_ = new QPushButton("Straight");
  turn_right_button_ = new QPushButton("Turn →");
  turn_row->addWidget(turn_left_button_);
  turn_row->addWidget(turn_straight_button_);
  turn_row->addWidget(turn_right_button_);
  root->addLayout(turn_row);

  auto * lane_row = new QHBoxLayout;
  lane_left_button_ = new QPushButton("← Left");
  lane_auto_button_ = new QPushButton(" Auto ");
  lane_right_button_ = new QPushButton("Right →");
  lane_row->addWidget(lane_left_button_);
  lane_row->addWidget(lane_auto_button_);
  lane_row->addWidget(lane_right_button_);
  root->addLayout(lane_row);

  setLayout(root);

  node_ = std::make_shared<rclcpp::Node>("kiapi_route_control_rviz_plugin");

  turn_client_ = node_->create_client<SetTurnPreference>(
    "/planning/mission_planning/manual_lane_change_handler/set_turn_preference");
  lane_client_ = node_->create_client<SetPreferredLane>(
    "/planning/mission_planning/manual_lane_change_handler/set_preferred_lane");

  connect(turn_left_button_, &QPushButton::clicked, this, [this]() {
    send_turn_step(SetTurnPreference::Request::STEP_LEFT);
  });
  connect(turn_straight_button_, &QPushButton::clicked, this, [this]() {
    send_turn_step(SetTurnPreference::Request::SET_STRAIGHT);
  });
  connect(turn_right_button_, &QPushButton::clicked, this, [this]() {
    send_turn_step(SetTurnPreference::Request::STEP_RIGHT);
  });
  connect(lane_left_button_, &QPushButton::clicked, this, [this]() {
    send_lane_change_request(SetPreferredLane::Request::LEFT);
  });
  connect(lane_auto_button_, &QPushButton::clicked, this, [this]() {
    send_lane_change_request(SetPreferredLane::Request::AUTO);
  });
  connect(lane_right_button_, &QPushButton::clicked, this, [this]() {
    send_lane_change_request(SetPreferredLane::Request::RIGHT);
  });

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this]() { rclcpp::spin_some(node_); });
  timer_->start(100);
}

void RouteControlPanel::send_turn_step(uint8_t step_direction)
{
  if (!turn_client_->wait_for_service(std::chrono::seconds(1))) {
    qWarning("RouteControlPanel: set_turn_preference service not available");
    return;
  }

  auto request = std::make_shared<SetTurnPreference::Request>();
  request->step_direction = step_direction;

  turn_client_->async_send_request(
    request, [step_direction](rclcpp::Client<SetTurnPreference>::SharedFuture response) {
      const auto & res = response.get()->status;
      const char * label =
        step_direction == SetTurnPreference::Request::STEP_LEFT     ? "LEFT"
        : step_direction == SetTurnPreference::Request::STEP_RIGHT  ? "RIGHT"
        : step_direction == SetTurnPreference::Request::SET_STRAIGHT ? "STRAIGHT"
                                                                    : "UNKNOWN";
      if (!res.success) {
        qWarning(
          "RouteControlPanel: turn step %s -> blocked/failed: %s", label, res.message.c_str());
        return;
      }
      qInfo("RouteControlPanel: turn step %s -> %s", label, res.message.c_str());
    });
}

void RouteControlPanel::send_lane_change_request(uint8_t direction)
{
  if (!lane_client_->wait_for_service(std::chrono::seconds(1))) {
    qWarning("RouteControlPanel: set_preferred_lane service not available");
    return;
  }

  auto request = std::make_shared<SetPreferredLane::Request>();
  request->lane_change_direction = direction;

  lane_client_->async_send_request(
    request, [direction](rclcpp::Client<SetPreferredLane>::SharedFuture response) {
      const auto & res = response.get()->status;
      qInfo(
        "RouteControlPanel: lane change %s -> Success: %d, Message: %s",
        direction == SetPreferredLane::Request::LEFT    ? "LEFT"
        : direction == SetPreferredLane::Request::RIGHT ? "RIGHT"
                                                        : "AUTO",
        res.success, res.message.c_str());
    });
}

}  // namespace kiapi_route_control_rviz_plugin
