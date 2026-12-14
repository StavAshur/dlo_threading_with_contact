cmake_minimum_required(VERSION 3.0.2)
project(hand_eye_calibration)

find_package(catkin REQUIRED COMPONENTS rospy)

catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/capture_poses.py
  scripts/compute_hand_eye.py
  scripts/publish_calibration.py
  scripts/make_board.py
  scripts/test_detection.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
