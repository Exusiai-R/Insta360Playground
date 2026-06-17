cmake_minimum_required(VERSION 3.8)
project(insta360_virtual_cameras)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)

find_path(OPENCV_CUDAWARPING_INCLUDE_DIR
  NAMES opencv2/cudawarping.hpp
  PATHS /usr/local/include/opencv4 /usr/include/opencv4
)
find_library(OPENCV_CUDAWARPING_LIBRARY
  NAMES opencv_cudawarping
  PATHS /usr/local/lib /usr/lib/aarch64-linux-gnu
)

add_executable(virtual_cameras src/virtual_cameras.cpp)
ament_target_dependencies(virtual_cameras
  rclcpp
  cv_bridge
  sensor_msgs
  std_msgs
  OpenCV
)
target_link_libraries(virtual_cameras ${OpenCV_LIBRARIES})
if(OPENCV_CUDAWARPING_INCLUDE_DIR AND OPENCV_CUDAWARPING_LIBRARY)
  target_compile_definitions(virtual_cameras PRIVATE INSTA360_HAS_OPENCV_CUDA=1)
  target_include_directories(virtual_cameras PRIVATE ${OPENCV_CUDAWARPING_INCLUDE_DIR})
  target_link_libraries(virtual_cameras ${OPENCV_CUDAWARPING_LIBRARY})
  message(STATUS "insta360_virtual_cameras: enabling OpenCV CUDA remap via ${OPENCV_CUDAWARPING_LIBRARY}")
else()
  message(WARNING "insta360_virtual_cameras: OpenCV cudawarping not found, CUDA remap disabled")
endif()

install(TARGETS virtual_cameras
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/virtual_camera_tuner.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch docs
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
