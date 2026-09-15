#ifndef KIAPI_CONTROL_PANEL_HPP
#define KIAPI_CONTROL_PANEL_HPP

#ifndef Q_MOC_RUN
#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <my_custom_msgs/msg/control_message1.hpp>
#include <my_custom_msgs/msg/control_message2.hpp>
#endif

#include <QPushButton>
#include <QVBoxLayout>
#include <QTimer>

namespace kiapi_control_panel
{

class ControlPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit ControlPanel(QWidget * parent = nullptr);
  virtual ~ControlPanel();

  void onInitialize() override;

protected Q_SLOTS:
  void toggleControlSW();
  void toggleEPS_En();
  void toggleSCC_En();
  void toggleTurnSig_L();
  void toggleTurnSig_R();
  void publishMessage();

protected:
  QPushButton * btn_controlsw_;
  QPushButton * btn_eps_en_;
  QPushButton * btn_scc_en_;
  QPushButton * btn_turn_sig_L_;
  QPushButton * btn_turn_sig_R_;

  void updateButtonColors();
  void setOtherButtonsEnabled(bool enabled);

  // State variables
  bool controlsw_;
  bool eps_en_;
  bool scc_en_;
  bool turn_sig_L_;
  bool turn_sig_R_;

  // ROS 2 
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<my_custom_msgs::msg::ControlMessage1>::SharedPtr publisher1_;
  rclcpp::Publisher<my_custom_msgs::msg::ControlMessage2>::SharedPtr publisher2_;
  QTimer * message_timer_;
};

}  // namespace kiapi_control_panel

#endif  // KIAPI_CONTROL_PANEL_HPP
