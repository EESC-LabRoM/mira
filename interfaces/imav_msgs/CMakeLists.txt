cmake_minimum_required(VERSION 3.8)
project(imav_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BarRange.msg"
  "msg/DollCount.msg"
  "msg/GateDetection.msg"
  "msg/GatePose.msg"
  "msg/HotSpot.msg"
  "msg/WaypointOffset.msg"
  "msg/NodeHealth.msg"
  "msg/PhaseStatus.msg"
  "action/RunManeuver.action"
  DEPENDENCIES std_msgs geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
