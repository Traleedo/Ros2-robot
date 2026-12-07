cmake_minimum_required(VERSION 3.8)
project(sorting_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/verify_pipeline.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
