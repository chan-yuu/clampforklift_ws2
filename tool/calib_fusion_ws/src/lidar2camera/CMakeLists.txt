cmake_minimum_required(VERSION 3.0.2)
project(lidar2camera)

## Specify C++17 standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "-g3 -O -Wall")

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  pcl_conversions
  pcl_ros
)

## Find other required packages
find_package(Pangolin 0.6 REQUIRED)
find_package(PCL REQUIRED)
find_package(Boost REQUIRED system)
find_package(jsoncpp REQUIRED)
# OpenCV dependencies
find_package(OpenCV REQUIRED)


## Declare a catkin package
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs sensor_msgs pcl_conversions pcl_ros
)

## Specify include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${Pangolin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/include
  ${PROJECT_SOURCE_DIR}/src
)

## Link directories
link_directories(
  ${Pangolin_LIBRARY_DIRS}
  ${OpenCV_LIBRARY_DIRS}
)

## Declare the executable
add_executable(run_lidar2camera src/run_lidar2camera.cpp)

## Specify libraries to link a library or executable target against
target_link_libraries(run_lidar2camera
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${Pangolin_LIBRARIES}
  ${OpenCV_LIBS}
  ${Boost_SYSTEM_LIBRARY}
  jsoncpp_lib
)

## Install target
install(TARGETS run_lidar2camera
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Install include directory
install(DIRECTORY include/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

## Mark cpp header files for installation
install(DIRECTORY ${PROJECT_SOURCE_DIR}/include/
  DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.hpp"
)
