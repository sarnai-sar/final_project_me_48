cmake_minimum_required(VERSION 3.8)
project(final_project_me_48)

find_package(ament_cmake REQUIRED)

# Python-Nodes ausfuehrbar installieren
install(PROGRAMS
  scripts/traffic_manager_node.py
  scripts/boat_physics_node.py
  scripts/mapping_node.py
  scripts/mission_planner_node.py
  scripts/boat_controller_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES scripts/pilot_navigation.py scripts/boat_dynamics.py scripts/captain_status.py scripts/approach_progress.py scripts/run_events.py DESTINATION lib/${PROJECT_NAME})

# Welten, Modelle und Launch-Dateien installieren
install(DIRECTORY
  worlds
  models
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()