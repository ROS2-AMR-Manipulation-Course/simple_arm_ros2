cmake_minimum_required(VERSION 3.8)
project(simple_arm_description)

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)

install(DIRECTORY robots launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/fk_check.py scripts/check_model.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
