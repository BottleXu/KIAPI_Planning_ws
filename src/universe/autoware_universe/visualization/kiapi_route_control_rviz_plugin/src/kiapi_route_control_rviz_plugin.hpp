// Copyright 2026 Autoware Foundation
#ifndef KIAPI_ROUTE_CONTROL_RVIZ_PLUGIN_HPP_
#define KIAPI_ROUTE_CONTROL_RVIZ_PLUGIN_HPP_

#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QPushButton>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

#include <tier4_external_api_msgs/srv/set_preferred_lane.hpp>
#include <tier4_external_api_msgs/srv/set_turn_preference.hpp>

#include <memory>

namespace kiapi_route_control_rviz_plugin
{

class RouteControlPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit RouteControlPanel(QWidget * parent = nullptr);

private:
  void send_turn_step(uint8_t step_direction);
  void send_lane_change_request(uint8_t direction);

  QPushButton * turn_left_button_;
  QPushButton * turn_straight_button_;
  QPushButton * turn_right_button_;
  QPushButton * lane_left_button_;
  QPushButton * lane_auto_button_;
  QPushButton * lane_right_button_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<tier4_external_api_msgs::srv::SetTurnPreference>::SharedPtr turn_client_;
  rclcpp::Client<tier4_external_api_msgs::srv::SetPreferredLane>::SharedPtr lane_client_;
  QTimer * timer_;
};

}  // namespace kiapi_route_control_rviz_plugin

#endif  // KIAPI_ROUTE_CONTROL_RVIZ_PLUGIN_HPP_
