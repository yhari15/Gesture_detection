cmake_minimum_required(VERSION 3.0.2)
project(gem_planning)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS
  scripts/state_machine_node.py
  scripts/trajectory_planner_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch waypoints
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
