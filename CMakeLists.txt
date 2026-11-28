cmake_minimum_required(VERSION 3.0.2)
project(panda_fzi_motion)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/fzi_csv_trajectory.py scripts/dual_display_joint_state_bridge.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
