cmake_minimum_required(VERSION 3.8)
project(kiapi_route_control_rviz_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tier4_external_api_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)

add_library(kiapi_route_control_rviz_plugin SHARED
  src/kiapi_route_control_rviz_plugin.hpp
  src/kiapi_route_control_rviz_plugin.cpp
)

target_include_directories(kiapi_route_control_rviz_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(kiapi_route_control_rviz_plugin
  rclcpp
  rviz_common
  std_msgs
  tier4_external_api_msgs
)

target_link_libraries(kiapi_route_control_rviz_plugin Qt5::Widgets)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS kiapi_route_control_rviz_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
