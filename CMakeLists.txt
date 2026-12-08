cmake_minimum_required(VERSION 3.8)
project(final_project_me_48)
find_package(ament_cmake REQUIRED)
install(DIRECTORY worlds models launch
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
