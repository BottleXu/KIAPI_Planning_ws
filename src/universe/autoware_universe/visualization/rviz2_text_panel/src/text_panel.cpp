#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <QLabel>
#include <QVBoxLayout>
#include <QTimer>
#include <QMetaObject>
#include <map>
#include "novatel_oem7_msgs/msg/bestpos.hpp"

namespace rviz_text_panel
{

class TextPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit TextPanel(QWidget* parent = nullptr)
  : rviz_common::Panel(parent)
  {  
    qRegisterMetaType<uint32_t>("uint32_t");
    label_ = new QLabel("Waiting for GPS data...");
    label_->setAlignment(Qt::AlignCenter);

    auto layout = new QVBoxLayout;
    layout->addWidget(label_);
    setLayout(layout);

    node_ = rclcpp::Node::make_shared("gps_status_panel_node");

    subscription_ = node_->create_subscription<novatel_oem7_msgs::msg::BESTPOS>(
      "/novatel/oem7/bestpos", 10,
      [this](novatel_oem7_msgs::msg::BESTPOS::UniquePtr msg) {
        QMetaObject::invokeMethod(this, "updateStatus",
            Qt::QueuedConnection,
            Q_ARG(uint32_t, msg->pos_type.type));
      });

    timer_ = new QTimer(this);
    connect(timer_, &QTimer::timeout, this, &TextPanel::spinOnce);
    timer_->start(50);  // 20Hz

    initGpsStatusMap();
  }

public Q_SLOTS:
  void updateStatus(uint32_t pos_type)
  {
    QString status;
    QString color;

    auto it = gps_status_map_.find(pos_type);
    if (it != gps_status_map_.end()) {
      status = QString::fromStdString(it->second);
    } else {
      status = "unknown";
    }

    if (status == "fail") {
      color = "red";
    } else if (status == "single_gps") {
      color = "#90EE90"; // LightGreen
    } else if (status == "rtk_gps") {
      color = "green";
    } else {
      color = "yellow";
    }

    label_->setText("GPS 상태: " + status.toUpper());
    label_->setStyleSheet(QString("QLabel { color : %1; }").arg(color));
  }

private Q_SLOTS:
  void spinOnce()
  {
    rclcpp::spin_some(node_);
  }

private:
  void initGpsStatusMap()
  {
    gps_status_map_ = {
      // unknown
      {0,"unknown"},{8,"unknown"},{19,"unknown"},{67,"unknown"},
      {68,"unknown"},{73,"unknown"},{77,"unknown"},{79,"unknown"},
      // single_gps
      {1,"single_gps"},{2,"single_gps"},{16,"single_gps"},{17,"single_gps"},
      {52,"single_gps"},{53,"single_gps"},{54,"single_gps"},{70,"single_gps"},
      // rtk_gps
      {32,"rtk_gps"},{34,"rtk_gps"},{48,"rtk_gps"},{49,"rtk_gps"},
      {50,"rtk_gps"},{55,"rtk_gps"},{56,"rtk_gps"},{69,"rtk_gps"},
      {74,"rtk_gps"},{78,"rtk_gps"},{80,"rtk_gps"},
      // fail
      {71,"fail"},{72,"fail"}
    };
  }

private:
  QLabel* label_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<novatel_oem7_msgs::msg::BESTPOS>::SharedPtr subscription_;
  QTimer* timer_;
  std::map<uint32_t, std::string> gps_status_map_;
};

}  // namespace rviz_text_panel
Q_DECLARE_METATYPE(uint32_t)

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rviz_text_panel::TextPanel, rviz_common::Panel)
#include "text_panel.moc"

