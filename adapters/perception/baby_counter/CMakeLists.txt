cmake_minimum_required(VERSION 3.8)
project(baby_counter)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/baby_counter_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # Association and tally are pure numpy: no GPU, no engine, no ROS graph.
  add_test(NAME test_baby_counter
    COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_CURRENT_SOURCE_DIR}/test/test_baby_counter.py)
  set_tests_properties(test_baby_counter
    PROPERTIES ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:$ENV{PYTHONPATH}")
endif()

ament_package()
