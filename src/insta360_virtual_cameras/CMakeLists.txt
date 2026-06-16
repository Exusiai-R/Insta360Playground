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

add_executable(virtual_cameras src/virtual_cameras.cpp)
ament_target_dependencies(virtual_cameras
  rclcpp
  cv_bridge
  sensor_msgs
  std_msgs
  OpenCV
)
target_link_libraries(virtual_cameras ${OpenCV_LIBRARIES})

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
