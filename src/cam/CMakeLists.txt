cmake_minimum_required(VERSION 3.0.2)
project(cam)

find_package(Eigen3 REQUIRED)


find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  geometry_msgs
  std_msgs
  OpenCV
  cv_bridge
  msg
)


catkin_package(
  #INCLUDE_DIRS include
  #CATKIN_DEPENDS roscpp rospy geometry_msgs std_msgs
  CATKIN_DEPENDS msg
)

include_directories(
	${catkin_INCLUDE_DIRS}
	${EIGEN_INCLUDE_DIRS}
	)

install(PROGRAMS
  scripts/aruco_img_multi.py

  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
add_executable(aruco_detect src/aruco_detect.cpp)
target_link_libraries(aruco_detect ${catkin_LIBRARIES} ${Eigen3_LIBRARIES})

