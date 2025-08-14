cmake_minimum_required(VERSION 3.0.2)
project(camera_dev)

add_definitions(-std=c++11)
add_definitions(-DAPI_EXPORTS)
option(CUDA_USE_STATIC_CUDA_RUNTIME OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_BUILD_TYPE Debug)
set(EXECUTABLE_OUTPUT_PATH ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME})

file(GLOB OpenCV_LIBS "/usr/local/lib/libopencv_*.so.4.5.2")
include_directories(/usr/local/include/opencv4)
message(STATUS "Found OpenCV libraries: ${OpenCV_LIBS}")


include_directories(${PROJECT_SOURCE_DIR}/include/)
file(GLOB_RECURSE SRCS ${PROJECT_SOURCE_DIR}/src/*.cpp)

find_package(catkin REQUIRED COMPONENTS
  nodelet
  roscpp
  std_msgs
  sensor_msgs
  image_transport
  cv_bridge
  #std_srvs
  #rosconsole
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_package(
    INCLUDE_DIRS include
    LIBRARIES camera_node
    CATKIN_DEPENDS nodelet roscpp sensor_msgs image_transport cv_bridge std_srvs pluginlib
)

add_library(${PROJECT_NAME} ${SRCS})
add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})



# install(TARGETS ${PROJECT_NAME}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
# )

# install(FILES cameranode.h
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
# )

# install(FILES config/camera_dev_params.yaml
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
# )