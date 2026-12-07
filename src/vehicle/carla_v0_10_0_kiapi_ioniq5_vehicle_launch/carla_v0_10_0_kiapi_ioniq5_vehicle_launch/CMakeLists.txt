cmake_minimum_required(VERSION 3.5)
project(carla_v0_10_0_kiapi_ioniq5_vehicle_launch)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

install(PROGRAMS
  scripts/carla_vehicle_interface.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME carla_vehicle_interface
)
install(PROGRAMS
  scripts/carla_ground_truth_localizer.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME carla_ground_truth_localizer
)

ament_auto_package(INSTALL_TO_SHARE
  launch
  config
)
