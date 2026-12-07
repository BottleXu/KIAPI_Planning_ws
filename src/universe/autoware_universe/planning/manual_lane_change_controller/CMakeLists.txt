cmake_minimum_required(VERSION 3.14)
project(manual_lane_change_controller)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME}_corridor_search SHARED
  src/corridor_search.cpp
)

ament_auto_add_library(${PROJECT_NAME}_goal_guard SHARED
  src/goal_guard_node.cpp
)
target_link_libraries(${PROJECT_NAME}_goal_guard ${PROJECT_NAME}_corridor_search)

rclcpp_components_register_node(${PROJECT_NAME}_goal_guard
  PLUGIN "manual_lane_change_controller::GoalGuardNode"
  EXECUTABLE goal_guard_node
)

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
  config
)
