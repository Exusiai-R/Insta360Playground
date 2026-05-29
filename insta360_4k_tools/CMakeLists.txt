cmake_minimum_required(VERSION 3.8)
project(insta360_4k_tools)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  insta360_4k_tools/bag_to_mp4.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME bag_to_mp4
)

install(FILES
  README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
