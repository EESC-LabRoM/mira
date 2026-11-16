cmake_minimum_required(VERSION 3.8)
project(localization_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(optitrack_converter src/optitrack_converter.cpp)
target_compile_features(optitrack_converter PUBLIC cxx_std_17)
target_include_directories(optitrack_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(optitrack_converter
  geometry_msgs px4_msgs tf2 tf2_geometry_msgs)

add_library(lio_converter src/lio_converter.cpp)
target_compile_features(lio_converter PUBLIC cxx_std_17)
target_include_directories(lio_converter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(lio_converter nav_msgs px4_msgs)

add_executable(optitrack_bridge_node src/optitrack_bridge_node.cpp)
target_compile_features(optitrack_bridge_node PUBLIC cxx_std_17)
target_link_libraries(optitrack_bridge_node optitrack_converter)
ament_target_dependencies(optitrack_bridge_node
  geometry_msgs px4_msgs rclcpp tf2_geometry_msgs tf2_ros)

add_executable(lio_px4_bridge_node src/lio_bridge_node.cpp)
target_compile_features(lio_px4_bridge_node PUBLIC cxx_std_17)
target_link_libraries(lio_px4_bridge_node lio_converter)
ament_target_dependencies(lio_px4_bridge_node nav_msgs px4_msgs rclcpp)

install(TARGETS optitrack_converter lio_converter optitrack_bridge_node lio_px4_bridge_node
  EXPORT export_localization_bridge
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_localization_bridge HAS_LIBRARY_TARGET)
ament_export_dependencies(geometry_msgs nav_msgs px4_msgs tf2 tf2_geometry_msgs)

ament_package()
