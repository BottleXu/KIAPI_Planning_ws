cmake_minimum_required(VERSION 3.14)
project(autoware_planner_selector)

find_package(autoware_cmake REQUIRED)
find_package(autoware_agnocast_wrapper REQUIRED)
autoware_package()

ament_auto_add_library(${PROJECT_NAME}_node SHARED
  src/node.cpp
)

autoware_agnocast_wrapper_register_node(${PROJECT_NAME}_node
  PLUGIN "autoware::planner_selector::PlannerSelectorNode"
  EXECUTABLE ${PROJECT_NAME}_exe
  ROS2_EXECUTOR SingleThreadedExecutor
  AGNOCAST_EXECUTOR CallbackIsolatedAgnocastExecutor
)

unset(PYTHON_EXECUTABLE CACHE)
unset(PYTHON_EXECUTABLE)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SelectPlanner.srv"
)

if(${rosidl_cmake_VERSION} VERSION_LESS 2.5.0)
  rosidl_target_interfaces(${PROJECT_NAME}_node
    ${PROJECT_NAME} "rosidl_typesupport_cpp")
else()
  rosidl_get_typesupport_target(
    cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
  target_link_libraries(${PROJECT_NAME}_node "${cpp_typesupport_target}")
endif()

autoware_ament_auto_package(INSTALL_TO_SHARE
  launch
  config
)
