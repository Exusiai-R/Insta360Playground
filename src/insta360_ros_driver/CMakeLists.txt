cmake_minimum_required(VERSION 3.5)
project(insta360_ros_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PkgConfig REQUIRED)

pkg_check_modules(GST REQUIRED
  gstreamer-1.0
  gstreamer-app-1.0
  gstreamer-video-1.0
)

pkg_check_modules(AVCODEC REQUIRED libavcodec)
pkg_check_modules(AVUTIL REQUIRED libavutil)
pkg_search_module(SWSCALE REQUIRED libswscale)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${AVCODEC_INCLUDE_DIRS}
  ${AVUTIL_INCLUDE_DIRS}
  ${SWSCALE_INCLUDE_DIRS}
)

link_directories(
  ${PROJECT_SOURCE_DIR}/lib
  ${PROJECT_SOURCE_DIR}/include
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# Install the proprietary SDK runtime into the ROS prefix lib directory so
# sourcing install/setup.bash makes it discoverable by the dynamic loader.
install(
  FILES lib/libCameraSDK.so
  DESTINATION lib
)

add_executable(${PROJECT_NAME} src/main.cpp)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  sensor_msgs
)

target_link_libraries(${PROJECT_NAME}
  CameraSDK
)

set_target_properties(${PROJECT_NAME} PROPERTIES
  BUILD_RPATH "${PROJECT_SOURCE_DIR}/lib"
  INSTALL_RPATH "$ORIGIN/.."
)

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(decoder src/decoder.cpp)

ament_target_dependencies(decoder
  rclcpp
  cv_bridge
  sensor_msgs
  std_msgs
  OpenCV
)

target_include_directories(decoder PRIVATE
  ${GST_INCLUDE_DIRS}
)

target_compile_options(decoder PRIVATE
  ${GST_CFLAGS_OTHER}
)

target_link_libraries(decoder
  ${OpenCV_LIBRARIES}
  ${AVCODEC_LIBRARIES}
  ${AVUTIL_LIBRARIES}
  ${SWSCALE_LIBRARIES}
  ${GST_LIBRARIES}
)

install(TARGETS decoder
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(equirectangular_cpp src/equirectangular.cpp)

ament_target_dependencies(equirectangular_cpp
  rclcpp
  cv_bridge
  OpenCV
)

target_link_libraries(equirectangular_cpp
  ${OpenCV_LIBRARIES}
)

install(TARGETS equirectangular_cpp
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/equirectangular.py
  scripts/calibrate.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
