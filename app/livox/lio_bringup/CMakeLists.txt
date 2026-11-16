cmake_minimum_required(VERSION 3.8)
project(lio_bringup)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(px4_msgs REQUIRED)


add_executable(px4_imu_adapter src/px4_imu_adapter.cpp)
target_include_directories(px4_imu_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(px4_imu_adapter rclcpp sensor_msgs px4_msgs)


add_executable(odometry_visualizer src/odometry_visualizer.cpp)
target_include_directories(odometry_visualizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(odometry_visualizer
  rclcpp nav_msgs geometry_msgs visualization_msgs tf2_ros)

install(TARGETS px4_imu_adapter odometry_visualizer
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

# Runtime Python executables.
install(PROGRAMS
  scripts/lio_config.py
  scripts/lio_config_gen.py
  scripts/static_tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/lio_config.py DESTINATION share/${PROJECT_NAME}/scripts)
install(DIRECTORY config Data launch DESTINATION share/${PROJECT_NAME})


ament_package()
