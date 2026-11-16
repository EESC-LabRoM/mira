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
  scripts/set_external_mode.py
  scripts/odometry_converter.py
  scripts/check_physical_frames.py
  scripts/window_detector_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config Data launch yolo
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # The tree tests tick against a fake node; the traj_* tests are pure geometry.
  # None of them need a ROS graph, so the suite stays fast and runnable anywhere.
  set(IMAV_BT_TESTS
    test_blackboard
    test_decorators
    test_trees_smoke
    test_flight
    test_flight_manager
    test_stream_handoff
    test_flight_backend
    test_services
    test_maneuver_behaviours
    test_perception
    test_traj_segments
    test_traj_corrector
    test_traj_clearance
    test_traj_maneuvers
    test_traj_executor
    test_repo_layout
    test_window_detector
    test_sam3
    test_disc_align
  )

  # The one test that DOES need the rest of the workspace: it measures the
  # anchors against imav_arena's collision geometry with imav_bt.traj_gen.arena.
  # It skips itself when imav_arena is not importable, so the list above stays
  # runnable on a bare machine.
  list(APPEND IMAV_BT_TESTS test_arena_clearance)

  foreach(imav_bt_test ${IMAV_BT_TESTS})
    add_test(NAME ${imav_bt_test}
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_CURRENT_SOURCE_DIR}/test/${imav_bt_test}.py)
  endforeach()

  # The tests import `imav_bt` straight from the source tree so they can run
  # before/without an install step.
  set_tests_properties(${IMAV_BT_TESTS}
    PROPERTIES ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:$ENV{PYTHONPATH}")
endif()

ament_package()
