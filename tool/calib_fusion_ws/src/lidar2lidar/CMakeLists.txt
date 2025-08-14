cmake_minimum_required(VERSION 2.8.3)
project(lidar2lidar)

# Compile options
set(CMAKE_CXX_FLAGS "-std=c++11 -g -Wall")
set(CMAKE_CXX_STANDARD 14)

# ROS dependencies
find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  pcl_ros
  pcl_conversions
)

# PCL dependencies
find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})

# Pangolin dependencies
find_package(Pangolin REQUIRED)
include_directories(${Pangolin_INCLUDE_DIRS})
link_directories(${Pangolin_LIBRARY_DIRS})

# Boost dependencies
find_package(Boost REQUIRED system)
include_directories(${Boost_INCLUDE_DIRS})

# OpenCV dependencies
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# JSONCPP dependencies
find_package(jsoncpp REQUIRED)
include_directories(${jsoncpp_INCLUDE_DIRS})

# Include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${Pangolin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${jsoncpp_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/include
  ${PROJECT_SOURCE_DIR}/src
)

# Catkin package
catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs std_msgs pcl_ros pcl_conversions
)

# Set output directories
# set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/lib)
# set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin) 

# Add library
file(GLOB_RECURSE PARSER_PATH src/*.cpp)
add_library(${PROJECT_NAME} STATIC ${PARSER_PATH})

# Link libraries
target_link_libraries(${PROJECT_NAME}
  jsoncpp
  ${PCL_LIBRARIES}
  ${Pangolin_LIBRARIES}
  ${OpenCV_LIBS}
  ${Boost_SYSTEM_LIBRARY}
  ${catkin_LIBRARIES}
)

# Add executable
add_executable(run_lidar2lidar src/run_lidar2lidar.cpp)

# Link the executable with libraries
target_link_libraries(run_lidar2lidar
  ${PROJECT_NAME}
  jsoncpp
  ${PCL_LIBRARIES}
  ${Pangolin_LIBRARIES}
  ${catkin_LIBRARIES}
)
