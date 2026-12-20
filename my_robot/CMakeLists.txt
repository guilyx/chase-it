cmake_minimum_required(VERSION 3.0.2)
project(my_robot)

find_package(catkin REQUIRED)

catkin_package()

install(DIRECTORY launch meshes sdf urdf worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES config.rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
