cmake_minimum_required(VERSION 3.8)
project(camera_yolo_panel)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)

set(CMAKE_AUTOMOC ON)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets)

add_library(camera_yolo_panel SHARED
  src/camera_yolo_panel.cpp
)

target_include_directories(camera_yolo_panel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(camera_yolo_panel
  Qt5::Widgets
  Qt5::Core
  Qt5::Gui
)

ament_target_dependencies(camera_yolo_panel
  rclcpp
  rviz_common
  rviz_rendering
)

# Prevents pluginlib from complaining about not exporting the class
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS camera_yolo_panel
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
)
ament_package()
