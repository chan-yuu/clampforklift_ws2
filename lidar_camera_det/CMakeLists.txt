cmake_minimum_required(VERSION 3.0.2)
project(lidar_camera_det)

# 使用 C++11 标准
add_definitions(-std=c++11)
add_definitions(-DAPI_EXPORTS)
option(CUDA_USE_STATIC_CUDA_RUNTIME OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_BUILD_TYPE Debug)
set(EXECUTABLE_OUTPUT_PATH ${CATKIN_DEVEL_PREFIX}/lib/${PROJECT_NAME})

# 检测系统架构
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    set(ARCHITECTURE "arm64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
    set(ARCHITECTURE "amd64")
else()
    set(ARCHITECTURE "unknown")
endif()

message(STATUS "Lidar camera det detected architecture: ${ARCHITECTURE}")

# 根据架构设置 OpenCV 编译选项
if(ARCHITECTURE STREQUAL "arm64")
    message(STATUS "Configuring for ARM64 include lib")
    # CUDA
    message(STATUS "Configuring for ARM64 cuda architecture")
    string(REPLACE "-fPIC" "" CUDA_NVCC_FLAGS "${CUDA_NVCC_FLAGS}")
    set(CUDA_NVCC_FLAGS "${CUDA_NVCC_FLAGS} -std=c++11 -g -G -gencode arch=compute_53,code=sm_53")
    # TensorRT
    include_directories(/usr/include/aarch64-linux-gnu/)
    link_directories(/usr/lib/aarch64-linux-gnu/)
elseif(ARCHITECTURE STREQUAL "amd64")
    message(STATUS "Configuring for AMD64 include lib")
    # TensorRT
    include_directories(/home/jkroly/Jkroly/TensorRT-8.5.3/include)
    link_directories(/home/jkroly/Jkroly/TensorRT-8.5.3/lib/)
    
else()
    message(FATAL_ERROR "Unsupported architecture: ${ARCHITECTURE}")
endif()

file(GLOB OpenCV_LIBS "/usr/local/lib/libopencv_*.so.4.5.2")
include_directories(/usr/local/include/opencv4)
message(STATUS "Found OpenCV libraries: ${OpenCV_LIBS}")

# CUDA
set(CMAKE_CUDA_COMPILER /usr/local/cuda/bin/nvcc)
enable_language(CUDA)
include_directories(/usr/local/cuda/include)
link_directories(/usr/local/cuda/lib64)

include_directories(${PROJECT_SOURCE_DIR}/include/)
file(GLOB_RECURSE INCLUDES ${PROJECT_SOURCE_DIR}/include/*.h)
file(GLOB_RECURSE SRCS ${PROJECT_SOURCE_DIR}/src/*.cpp)

# 添加 Nodelet 到依赖中
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  roslib
  cv_bridge
  car_interfaces
  image_transport
  tf2
  tf2_ros
  visualization_msgs
  nav_msgs
  geometry_msgs
  nodelet
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters segmentation visualization)
find_package(OpenMP REQUIRED)

include_directories(${PROJECT_SOURCE_DIR}/deepsort/include)
aux_source_directory(${PROJECT_SOURCE_DIR}/deepsort/src DEEPSORT_SRC_DIR)

add_library(deepsort SHARED ${DEEPSORT_SRC_DIR})
target_link_libraries(deepsort cudart nvinfer nvonnxparser)
target_include_directories(deepsort PRIVATE ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(deepsort ${OpenCV_LIBS})
# ====================

# ===== yolov8 =====
include_directories(${PROJECT_SOURCE_DIR}/yolov8/plugin/)
file(GLOB_RECURSE YOLOV8DET_PLUGIN_SRCS ${PROJECT_SOURCE_DIR}/yolov8/plugin/*.cu)
add_library(yolov8_det_plugins SHARED ${YOLOV8DET_PLUGIN_SRCS})
target_link_libraries(yolov8_det_plugins nvinfer cudart ${OpenCV_LIBS})

include_directories(${PROJECT_SOURCE_DIR}/yolov8/include)
aux_source_directory(${PROJECT_SOURCE_DIR}/yolov8/src YOLOV8_SRC_DIR)
add_library(yolov8_det SHARED ${YOLOV8_SRC_DIR})
target_link_libraries(yolov8_det nvinfer)
target_link_libraries(yolov8_det cudart)
target_link_libraries(yolov8_det yolov8_det_plugins)
target_link_libraries(yolov8_det ${OpenCV_LIBS})
# ====================

catkin_package(
  CATKIN_DEPENDS roscpp rospy std_msgs roslib cv_bridge car_interfaces image_transport tf2 tf2_ros visualization_msgs nav_msgs geometry_msgs nodelet pluginlib
  INCLUDE_DIRS include
  LIBRARIES deepsort yolov8_det yolov8_det_plugins
)

# 创建 Nodelet 库而非可执行文件
add_library(${PROJECT_NAME} ${INCLUDES} ${SRCS})

target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS})
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})
target_include_directories(${PROJECT_NAME} PRIVATE ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} ${PCL_LIBRARIES})
target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX)
target_link_libraries(${PROJECT_NAME} yolov8_det)
target_link_libraries(${PROJECT_NAME} deepsort)

# 添加依赖关系
add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# 安装 Nodelet 库
install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

# 安装头文件
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

# 安装 Plugin 描述文件
install(FILES nodelet_plugins.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

