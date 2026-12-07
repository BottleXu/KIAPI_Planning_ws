#include "control_panel.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <QDebug>
#include <QLabel>
#include <QHBoxLayout>
#include <rviz_common/display_context.hpp>

namespace kiapi_control_panel
{

ControlPanel::ControlPanel(QWidget * parent)
: rviz_common::Panel(parent),
  controlsw_(false),
  eps_en_(false),
  scc_en_(false),
  turn_sig_L_(false),
  turn_sig_R_(false)
{
  QVBoxLayout * layout = new QVBoxLayout;
  
  QLabel * title_label = new QLabel("<b>KIAPI Control Panel</b>");
  layout->addWidget(title_label);

  btn_controlsw_ = new QPushButton("Control SW");
  btn_eps_en_ = new QPushButton("EPS_en");
  btn_scc_en_ = new QPushButton("SCC_en");
  btn_turn_sig_L_ = new QPushButton("turn_sig_L");
  btn_turn_sig_R_ = new QPushButton("turn_sig_R");

  QHBoxLayout * top_row_layout = new QHBoxLayout;
  top_row_layout->addWidget(btn_controlsw_);
  top_row_layout->addWidget(btn_eps_en_);
  top_row_layout->addWidget(btn_scc_en_);
  
  QHBoxLayout * bottom_row_layout = new QHBoxLayout;
  bottom_row_layout->addWidget(btn_turn_sig_L_);
  bottom_row_layout->addWidget(btn_turn_sig_R_);

  layout->addLayout(top_row_layout);
  layout->addLayout(bottom_row_layout);

  setLayout(layout);

  connect(btn_controlsw_, &QPushButton::clicked, this, &ControlPanel::toggleControlSW);
  connect(btn_eps_en_, &QPushButton::clicked, this, &ControlPanel::toggleEPS_En);
  connect(btn_scc_en_, &QPushButton::clicked, this, &ControlPanel::toggleSCC_En);
  connect(btn_turn_sig_L_, &QPushButton::clicked, this, &ControlPanel::toggleTurnSig_L);
  connect(btn_turn_sig_R_, &QPushButton::clicked, this, &ControlPanel::toggleTurnSig_R);

  setOtherButtonsEnabled(false);
  updateButtonColors();

  message_timer_ = new QTimer(this);
  connect(message_timer_, &QTimer::timeout, this, &ControlPanel::publishMessage);
}

ControlPanel::~ControlPanel()
{
}

void ControlPanel::onInitialize()
{
  node_ = this->getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  publisher1_ = node_->create_publisher<my_custom_msgs::msg::ControlMessage1>("KIAPI/Control1", 10);
  publisher2_ = node_->create_publisher<my_custom_msgs::msg::ControlMessage2>("KIAPI/Control2", 10);
  message_timer_->start(10);
}

void ControlPanel::toggleControlSW()
{
  controlsw_ = !controlsw_;
  setOtherButtonsEnabled(controlsw_);
  updateButtonColors();
}

void ControlPanel::toggleEPS_En()
{
  if (controlsw_) {
    eps_en_ = !eps_en_;
    updateButtonColors();
  }
}

void ControlPanel::toggleSCC_En()
{
  if (controlsw_) {
    scc_en_ = !scc_en_;
    updateButtonColors();
  }
}

void ControlPanel::toggleTurnSig_L()
{
  if (controlsw_) {
    turn_sig_L_ = !turn_sig_L_;
    updateButtonColors();
  }
}

void ControlPanel::toggleTurnSig_R()
{
  if (controlsw_) {
    turn_sig_R_ = !turn_sig_R_;
    updateButtonColors();
  }
}

void ControlPanel::setOtherButtonsEnabled(bool enabled)
{
  btn_eps_en_->setEnabled(enabled);
  btn_scc_en_->setEnabled(enabled);
  btn_turn_sig_L_->setEnabled(enabled);
  btn_turn_sig_R_->setEnabled(enabled);
  
  if (!enabled) {
    eps_en_ = false;
    scc_en_ = false;
    turn_sig_L_ = false;
    turn_sig_R_ = false;
  }
}

void ControlPanel::updateButtonColors()
{
  QString on_style = "QPushButton { background-color: #4CAF50; color: white; font-weight: bold; }";
  QString off_style = "QPushButton { background-color: #f0f0f0; color: black; }";
  QString disabled_style = "QPushButton { background-color: #d3d3d3; color: gray; }";

  btn_controlsw_->setStyleSheet(controlsw_ ? on_style : off_style);

  if (controlsw_) {
    btn_eps_en_->setStyleSheet(eps_en_ ? on_style : off_style);
    btn_scc_en_->setStyleSheet(scc_en_ ? on_style : off_style);
    btn_turn_sig_L_->setStyleSheet(turn_sig_L_ ? on_style : off_style);
    btn_turn_sig_R_->setStyleSheet(turn_sig_R_ ? on_style : off_style);
  } else {
    btn_eps_en_->setStyleSheet(disabled_style);
    btn_scc_en_->setStyleSheet(disabled_style);
    btn_turn_sig_L_->setStyleSheet(disabled_style);
    btn_turn_sig_R_->setStyleSheet(disabled_style);
  }
}

void ControlPanel::publishMessage()
{
  if (!node_) return;

  auto ros_message = my_custom_msgs::msg::ControlMessage1();
  ros_message.header.stamp = node_->now();
  ros_message.header.frame_id = "KIAPI_frame_id";
  ros_message.controlsw = controlsw_;
  ros_message.eps_en = eps_en_;
  ros_message.scc_en = scc_en_;
  ros_message.turn_sig_l = turn_sig_L_;
  ros_message.turn_sig_r = turn_sig_R_;
  publisher1_->publish(ros_message);

  auto ros_message2 = my_custom_msgs::msg::ControlMessage2();
  ros_message2.header.stamp = node_->now();
  ros_message2.header.frame_id = "KIAPI_frame_id";
  ros_message2.eps_cmd = 0;
  ros_message2.acc_cmd = 1023;
  ros_message2.target_speed = 0;
  publisher2_->publish(ros_message2);
}

}  // namespace kiapi_control_panel

PLUGINLIB_EXPORT_CLASS(kiapi_control_panel::ControlPanel, rviz_common::Panel)
