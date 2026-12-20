cmake_minimum_required(VERSION 3.0.2)
project(eas_5022231236)

find_package(catkin REQUIRED COMPONENTS
  rospy std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs
  move_base_msgs actionlib actionlib_msgs message_generation
)

add_message_files(FILES ObstacleStatus.msg)
add_service_files(FILES StartPatrol.srv)
generate_messages(DEPENDENCIES std_msgs geometry_msgs)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs nav_msgs sensor_msgs
                 visualization_msgs move_base_msgs actionlib message_runtime
)

catkin_install_python(PROGRAMS
  scripts/mission_manager.py
  scripts/safety_monitor.py
  scripts/path_metrics.py
  scripts/analyze_pose.py
  scripts/frontier_explorer.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config maps
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
