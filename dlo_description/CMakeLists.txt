cmake_minimum_required(VERSION 3.0.2)
project(dlo_description)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/add_environment.py
  scripts/make_chuck_mesh.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY urdf meshes config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
