cmake_minimum_required(VERSION 3.0.2)
project(person_following_sim)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  people_msgs
  rospy
)

catkin_package(
  CATKIN_DEPENDS gazebo_msgs people_msgs rospy
)

catkin_install_python(PROGRAMS
  scripts/simulation_test_target.py
  scripts/synthetic_person_publisher.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
