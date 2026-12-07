#include "camera_yolo_panel.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <QDebug>

namespace camera_yolo_panel
{

CameraYoloPanel::CameraYoloPanel(QWidget * parent)
: rviz_common::Panel(parent),
  cam_running_(false),
  yolo_running_(false),
  cam_ready_(false),
  yolo_ready_(false),
  cam_error_(false),
  yolo_error_(false)
{
  cam_process_ = new QProcess(this);
  cam_process_->setProcessChannelMode(QProcess::MergedChannels);

  yolo_process_ = new QProcess(this);
  yolo_process_->setProcessChannelMode(QProcess::MergedChannels);

  rqt_process_ = new QProcess(this);
  rqt_process_->setProcessChannelMode(QProcess::MergedChannels);

  // Setup UI
  QVBoxLayout * layout = new QVBoxLayout;
  QHBoxLayout * main_h_layout = new QHBoxLayout;

  // Left Column (Cam & YOLO)
  QVBoxLayout * cam_yolo_layout = new QVBoxLayout;
  QLabel * title_label = new QLabel("<b>Camera & YOLO</b>");
  cam_yolo_layout->addWidget(title_label);

  btn_start_cam_yolo_ = new QPushButton("Start");
  btn_stop_cam_yolo_ = new QPushButton("Stop");
  btn_stop_cam_yolo_->setEnabled(false);

  cam_yolo_layout->addWidget(btn_start_cam_yolo_);
  cam_yolo_layout->addWidget(btn_stop_cam_yolo_);

  lbl_cam_yolo_status_ = new QLabel("Status: Off");
  lbl_cam_yolo_status_->setStyleSheet("QLabel { color : black; }");
  cam_yolo_layout->addWidget(lbl_cam_yolo_status_);

  // Right Column (rqt_image_view)
  QVBoxLayout * rqt_layout = new QVBoxLayout;
  QLabel * rqt_title_label = new QLabel("<b>rqt_image_view</b>");
  rqt_layout->addWidget(rqt_title_label);

  btn_start_rqt_ = new QPushButton("Start");
  btn_stop_rqt_ = new QPushButton("Stop");
  btn_stop_rqt_->setEnabled(false);

  rqt_layout->addWidget(btn_start_rqt_);
  rqt_layout->addWidget(btn_stop_rqt_);

  lbl_rqt_status_ = new QLabel("rqt Status: Off");
  lbl_rqt_status_->setStyleSheet("QLabel { color : black; }");
  rqt_layout->addWidget(lbl_rqt_status_);

  // Combine
  main_h_layout->addLayout(cam_yolo_layout);
  main_h_layout->addLayout(rqt_layout);

  layout->addLayout(main_h_layout);
  setLayout(layout);

  // Connect signals
  connect(btn_start_cam_yolo_, &QPushButton::clicked, this, &CameraYoloPanel::startCamYolo);
  connect(btn_stop_cam_yolo_, &QPushButton::clicked, this, &CameraYoloPanel::stopCamYolo);
  connect(btn_start_rqt_, &QPushButton::clicked, this, &CameraYoloPanel::startRqt);
  connect(btn_stop_rqt_, &QPushButton::clicked, this, &CameraYoloPanel::stopRqt);

  connect(cam_process_, &QProcess::readyReadStandardOutput, this, &CameraYoloPanel::onCamProcessReadyReadStandardOutput);
  connect(yolo_process_, &QProcess::readyReadStandardOutput, this, &CameraYoloPanel::onYoloProcessReadyReadStandardOutput);

  connect(cam_process_, &QProcess::stateChanged, this, &CameraYoloPanel::onCamProcessStateChanged);
  connect(yolo_process_, &QProcess::stateChanged, this, &CameraYoloPanel::onYoloProcessStateChanged);
  connect(rqt_process_, &QProcess::stateChanged, this, &CameraYoloPanel::onRqtProcessStateChanged);

  connect(cam_process_, &QProcess::errorOccurred, this, &CameraYoloPanel::onCamProcessError);
  connect(yolo_process_, &QProcess::errorOccurred, this, &CameraYoloPanel::onYoloProcessError);
}

CameraYoloPanel::~CameraYoloPanel()
{
  stopCamYolo();
  stopRqt();
}

void CameraYoloPanel::onInitialize()
{
}

void CameraYoloPanel::startCamYolo()
{
  cam_error_ = false;
  yolo_error_ = false;
  cam_ready_ = false;
  yolo_ready_ = false;

  btn_start_cam_yolo_->setEnabled(false);
  btn_stop_cam_yolo_->setEnabled(true);
  
  lbl_cam_yolo_status_->setText("Status: Loading...");
  lbl_cam_yolo_status_->setStyleSheet("QLabel { color : orange; font-weight: bold; }");

  // Run camera bringup
  QString cam_cmd = "bash";
  QStringList cam_args;
  cam_args << "-c" << "source ~/yolo10_ws/install/setup.bash && exec ros2 launch my_camera_bringup camera.launch.py";
  cam_process_->start(cam_cmd, cam_args);

  // Run YOLO
  QString yolo_cmd = "bash";
  QStringList yolo_args;
  yolo_args << "-c" << "source /home/kiapi/KIAPI_planning_update_ws/install/setup.bash && exec ros2 launch custom_traffic_light_detector traffic_light_yolo.launch.py";
  yolo_process_->start(yolo_cmd, yolo_args);
}

void CameraYoloPanel::stopCamYolo()
{
  btn_stop_cam_yolo_->setEnabled(false);
  lbl_cam_yolo_status_->setText("Status: Stopping...");
  lbl_cam_yolo_status_->setStyleSheet("QLabel { color : orange; font-weight: bold; }");

  if (cam_process_->state() != QProcess::NotRunning) {
    cam_process_->terminate();
  }

  if (yolo_process_->state() != QProcess::NotRunning) {
    yolo_process_->terminate();
  }
}

void CameraYoloPanel::startRqt()
{
  btn_start_rqt_->setEnabled(false);
  btn_stop_rqt_->setEnabled(true);

  QString rqt_cmd = "bash";
  QStringList rqt_args;
  rqt_args << "-c" << "exec /opt/ros/humble/lib/rqt_image_view/rqt_image_view";
  rqt_process_->start(rqt_cmd, rqt_args);
}

void CameraYoloPanel::stopRqt()
{
  btn_stop_rqt_->setEnabled(false);
  lbl_rqt_status_->setText("rqt Status: Stopping...");
  lbl_rqt_status_->setStyleSheet("QLabel { color : orange; font-weight: bold; }");

  if (rqt_process_->state() != QProcess::NotRunning) {
    rqt_process_->terminate();
  }
}

void CameraYoloPanel::onCamProcessReadyReadStandardOutput()
{
  QByteArray data = cam_process_->readAllStandardOutput();
  QString output(data);
  // Optional: Parse output to check for specific "model loaded" keywords
  if (output.contains("Error", Qt::CaseInsensitive) || output.contains("Exception", Qt::CaseInsensitive)) {
    cam_error_ = true;
    updateCamYoloStatus();
  } else if (output.contains("started", Qt::CaseInsensitive)) {
    cam_ready_ = true;
    updateCamYoloStatus();
  }
}

void CameraYoloPanel::onYoloProcessReadyReadStandardOutput()
{
  QByteArray data = yolo_process_->readAllStandardOutput();
  QString output(data);
  if (output.contains("Error", Qt::CaseInsensitive) || output.contains("Exception", Qt::CaseInsensitive)) {
    yolo_error_ = true;
    updateCamYoloStatus();
  } else if (output.contains("Loaded successfully", Qt::CaseInsensitive) || output.contains("Map Loaded successfully", Qt::CaseInsensitive) || output.contains("Model loaded", Qt::CaseInsensitive)) {
    yolo_ready_ = true;
    updateCamYoloStatus();
  }
}

void CameraYoloPanel::onCamProcessStateChanged(QProcess::ProcessState state)
{
  cam_running_ = (state == QProcess::Running);
  updateCamYoloStatus();
}

void CameraYoloPanel::onYoloProcessStateChanged(QProcess::ProcessState state)
{
  yolo_running_ = (state == QProcess::Running);
  updateCamYoloStatus();
}

void CameraYoloPanel::onRqtProcessStateChanged(QProcess::ProcessState state)
{
  if (state == QProcess::NotRunning) {
    btn_start_rqt_->setEnabled(true);
    btn_stop_rqt_->setEnabled(false);
    lbl_rqt_status_->setText("rqt Status: Off");
    lbl_rqt_status_->setStyleSheet("QLabel { color : black; }");
  } else if (state == QProcess::Running) {
    lbl_rqt_status_->setText("rqt Status: Running");
    lbl_rqt_status_->setStyleSheet("QLabel { color : green; font-weight: bold; }");
  }
}

void CameraYoloPanel::onCamProcessError(QProcess::ProcessError error)
{
  Q_UNUSED(error);
  cam_error_ = true;
  cam_ready_ = false;
  updateCamYoloStatus();
}

void CameraYoloPanel::onYoloProcessError(QProcess::ProcessError error)
{
  Q_UNUSED(error);
  yolo_error_ = true;
  yolo_ready_ = false;
  updateCamYoloStatus();
}

void CameraYoloPanel::updateCamYoloStatus()
{
  if (cam_process_->state() == QProcess::NotRunning && yolo_process_->state() == QProcess::NotRunning) {
    cam_ready_ = false;
    yolo_ready_ = false;
    btn_start_cam_yolo_->setEnabled(true);
    btn_stop_cam_yolo_->setEnabled(false);
    lbl_cam_yolo_status_->setText("Status: Off");
    lbl_cam_yolo_status_->setStyleSheet("QLabel { color : black; }");
    return;
  }

  if (cam_error_ || yolo_error_) {
    lbl_cam_yolo_status_->setText("Status: Error");
    lbl_cam_yolo_status_->setStyleSheet("QLabel { color : red; font-weight: bold; }");
  } else if (cam_ready_ && yolo_ready_) {
    lbl_cam_yolo_status_->setText("Status: Completed (Running)");
    lbl_cam_yolo_status_->setStyleSheet("QLabel { color : green; font-weight: bold; }");
  } else if (cam_running_ && yolo_running_) {
    lbl_cam_yolo_status_->setText("Status: Loading...");
    lbl_cam_yolo_status_->setStyleSheet("QLabel { color : orange; font-weight: bold; }");
  }
}

}  // namespace camera_yolo_panel

PLUGINLIB_EXPORT_CLASS(camera_yolo_panel::CameraYoloPanel, rviz_common::Panel)
