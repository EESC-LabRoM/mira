cmake_minimum_required(VERSION 3.8)
project(thermal_cam)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Importable Python package: `from thermal_cam.sensor import find_bus`
ament_python_install_package(${PROJECT_NAME})

# Executable nodes — keep .py extension (house style from imav_bt)
install(PROGRAMS
  scripts/thermal_cam_node.py
  scripts/static_tf_broadcaster.py
  scripts/check_thermal_alignment.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config Data launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
