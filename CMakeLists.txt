cmake_minimum_required(VERSION 3.8)
project(final_project_me_48)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  ${PROJECT_NAME}/boat_physics.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY worlds models launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
