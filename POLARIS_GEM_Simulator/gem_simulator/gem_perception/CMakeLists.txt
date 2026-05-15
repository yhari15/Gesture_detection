cmake_minimum_required(VERSION 3.0.2)
project(gem_perception)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS
  scripts/yolo_node.py
  scripts/vlm_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
