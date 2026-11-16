cmake_minimum_required(VERSION 3.8)
project(imav_arena)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Importable from a launch file: `from imav_arena.derive_world import derive`.
ament_python_install_package(${PROJECT_NAME})

# Executable nodes. House style (planner, imav_bt): keep the .py extension so
# `ros2 run imav_arena derive_world.py` matches the name on disk.
install(PROGRAMS
  scripts/derive_world.py
  scripts/gz_mocap_bridge.py
  scripts/sensor_tf.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch models
  DESTINATION share/${PROJECT_NAME}
)

# The world itself, and the ERB it is generated from. derive_world.py finds
# arena.sdf through the share directory when installed, and relative to its own
# location when run from the source tree.
install(FILES arena.sdf arena.sdf.erb hangar.sdf phase4.sdf mission3_bench.sdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
