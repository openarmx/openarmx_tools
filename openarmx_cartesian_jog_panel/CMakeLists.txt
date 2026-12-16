cmake_minimum_required(VERSION 3.8)
project(openarmx_cartesian_jog_panel)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(openarmx_jog_interlock REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

add_library(${PROJECT_NAME} SHARED
  src/cartesian_jog_panel.cpp
  include/openarmx_cartesian_jog_panel/cartesian_jog_panel.hpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} Qt5::Core Qt5::Widgets)
ament_target_dependencies(${PROJECT_NAME}
  openarmx_jog_interlock
  controller_manager_msgs
  geometry_msgs
  pluginlib
  rcl_interfaces
  rclcpp
  rviz_common
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
)

pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES plugins/plugin_description.xml DESTINATION share/${PROJECT_NAME}/plugins)
install(FILES resource/${PROJECT_NAME} DESTINATION share/${PROJECT_NAME}/resource)
install(FILES README.md README_CN.md REFERENCE.md REFERENCE_CN.md package.xml DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(openarmx_jog_interlock pluginlib rclcpp rviz_common)
ament_package()
