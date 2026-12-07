cmake_minimum_required(VERSION 3.5)
project(carla_v0_10_0_kiapi_ioniq5_sensor_kit_launch)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

install(PROGRAMS
  scripts/carla_pointcloud_converter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME carla_pointcloud_converter
)
install(PROGRAMS
  scripts/carla_sensor_relay.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME carla_sensor_relay
)

ament_auto_package(INSTALL_TO_SHARE
  launch
  config
)
