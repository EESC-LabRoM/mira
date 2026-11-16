cmake_minimum_required(VERSION 3.8)
project(camera_publisher)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    $<$<COMPILE_LANGUAGE:CXX>:-Wall>
    $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
    $<$<COMPILE_LANGUAGE:CXX>:-Wpedantic>
  )
endif()

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d videoio)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(image_transport REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(camera_calibration_parsers REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GSTREAMER REQUIRED IMPORTED_TARGET gstreamer-1.0 gstreamer-app-1.0)
# VPI runs the undistortion warp on the GPU; ~10x less CPU than cv::remap.
find_package(vpi 3 REQUIRED)

install(DIRECTORY include/
  DESTINATION include
)

add_library(camera_publisher_core
  src/capture.cpp
  src/gst_capture.cpp
  src/calibration.cpp
  src/camera_node.cpp
)
target_include_directories(camera_publisher_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_compile_features(camera_publisher_core PUBLIC cxx_std_17)
target_link_libraries(camera_publisher_core PUBLIC ${OpenCV_LIBS} PkgConfig::GSTREAMER vpi)
ament_target_dependencies(camera_publisher_core PUBLIC
  sensor_msgs
  rclcpp
  image_transport
  camera_info_manager
  camera_calibration_parsers
  cv_bridge
  diagnostic_updater
)

add_executable(camera_node src/main.cpp)
target_link_libraries(camera_node PRIVATE camera_publisher_core)
target_compile_features(camera_node PRIVATE cxx_std_17)

install(TARGETS camera_publisher_core camera_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS scripts/static_tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY Data launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
