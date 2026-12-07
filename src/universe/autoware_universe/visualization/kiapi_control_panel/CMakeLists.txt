cmake_minimum_required(VERSION 3.8)
project(kiapi_control_panel)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(my_custom_msgs REQUIRED)

set(CMAKE_AUTOMOC ON)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets)

add_library(kiapi_control_panel SHARED
  src/control_panel.cpp
)

target_include_directories(kiapi_control_panel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(kiapi_control_panel
  Qt5::Widgets
  Qt5::Core
  Qt5::Gui
)

ament_target_dependencies(kiapi_control_panel
  rclcpp
  rviz_common
  rviz_rendering
  my_custom_msgs
)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS kiapi_control_panel
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(
  rclcpp
  rviz_common
  rviz_rendering
  my_custom_msgs
)
ament_package()
