#ifndef CAMERA_YOLO_PANEL_HPP
#define CAMERA_YOLO_PANEL_HPP

#ifndef Q_MOC_RUN
#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#endif

#include <QPushButton>
#include <QLabel>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QProcess>
#include <QTimer>

namespace camera_yolo_panel
{

class CameraYoloPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit CameraYoloPanel(QWidget * parent = nullptr);
  virtual ~CameraYoloPanel();

  void onInitialize() override;

protected Q_SLOTS:
  void startCamYolo();
  void stopCamYolo();
  void startRqt();
  void stopRqt();
  
  void onCamProcessReadyReadStandardOutput();
  void onYoloProcessReadyReadStandardOutput();
  void onCamProcessStateChanged(QProcess::ProcessState state);
  void onYoloProcessStateChanged(QProcess::ProcessState state);
  void onRqtProcessStateChanged(QProcess::ProcessState state);
  void onCamProcessError(QProcess::ProcessError error);
  void onYoloProcessError(QProcess::ProcessError error);

protected:
  QPushButton * btn_start_cam_yolo_;
  QPushButton * btn_stop_cam_yolo_;
  QPushButton * btn_start_rqt_;
  QPushButton * btn_stop_rqt_;

  QLabel * lbl_cam_yolo_status_;
  QLabel * lbl_rqt_status_;

  QProcess * cam_process_;
  QProcess * yolo_process_;
  QProcess * rqt_process_;
  
  void updateCamYoloStatus();
  bool cam_running_;
  bool yolo_running_;
  bool cam_ready_;
  bool yolo_ready_;
  bool cam_error_;
  bool yolo_error_;
};

}  // namespace camera_yolo_panel

#endif  // CAMERA_YOLO_PANEL_HPP
