cmake_minimum_required(VERSION 3.16)
project(openarmx_cartesian_trajectory_adapter)

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(kinematics_interface REQUIRED)
find_package(pinocchio REQUIRED CONFIG)
find_package(openarmx_interfaces REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(urdf REQUIRED)

add_executable(cartesian_trajectory_node src/cartesian_trajectory_node.cpp)
target_compile_features(cartesian_trajectory_node PUBLIC cxx_std_17)
target_include_directories(cartesian_trajectory_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(cartesian_trajectory_node
  control_msgs geometry_msgs kinematics_interface openarmx_interfaces pluginlib
  rclcpp rclcpp_action sensor_msgs tf2 tf2_geometry_msgs trajectory_msgs urdf)
target_link_libraries(cartesian_trajectory_node pinocchio::pinocchio)
install(TARGETS cartesian_trajectory_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

ament_package()
