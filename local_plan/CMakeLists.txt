cmake_minimum_required(VERSION 3.0.2)
project(local_plan)

# Eigen
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})


find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  message_runtime
  nav_msgs
  roscpp
  rospy
  std_msgs
  tf
  tf2_ros
  car_interfaces
)



include_directories(
    include
    ${catkin_INCLUDE_DIRS}
)

catkin_package(
 CATKIN_DEPENDS geometry_msgs message_generation message_runtime nav_msgs roscpp rospy std_msgs car_interfaces
)

add_library(
    LOCAL_PATH_SEARCHER_LIB SHARED
    src/rs_path.cpp
    src/costmap_subscriber.cpp
    src/goal_pose_subscriber.cpp
    src/init_pose_subscriber.cpp
    src/hybrid_a_star.cpp
    src/hybrid_a_star_flow.cpp
)

target_link_libraries(
    LOCAL_PATH_SEARCHER_LIB
    ${catkin_LIBRARIES}
)

add_executable(local_planning src/run_hybrid_astar.cpp)
target_link_libraries(local_planning LOCAL_PATH_SEARCHER_LIB)
add_dependencies(local_planning ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS} car_interfaces_generate_messages_cpp)
