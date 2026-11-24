cmake_minimum_required(VERSION 3.8)
project(mira_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes calibration DESTINATION share/${PROJECT_NAME})
install(FILES model.config DESTINATION share/${PROJECT_NAME})
ament_environment_hooks(hooks/gz_resource_path.dsv)

ament_package()
