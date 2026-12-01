cmake_minimum_required(VERSION 3.8)
project(imav_bt)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Importable Python module: `from imav_bt.trees.root import build_root`.
# Same mechanism depth_estimator uses for its package module.
ament_python_install_package(${PROJECT_NAME})

# Executable nodes. House style: keep the .py extension so launch files refer to
# `executable='bt_node.py'`.
install(PROGRAMS
  scripts/arena_markers.py
  scripts/disc_detector.py
  scripts/check_sam3_image.py
  scripts/check_payload_servo.py
  scripts/check_disc_alignment.py
  scripts/bt_node.py
  scripts/payload_node.py
  scripts/payload_static_tf.py
  scripts/led_strip_node.py
  scripts/mock_arena.py
  scripts/traj_gen_node.py
  scripts/waypoint_corrector_node.py
  scripts/px4_flight_manager.py
  scripts/pos_cmd_to_raptor.py
  scripts/odometry_converter.py
  scripts/check_physical_frames.py
  scripts/window_detector_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config Data launch yolo
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
