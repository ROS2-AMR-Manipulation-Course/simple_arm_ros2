cmake_minimum_required(VERSION 3.8)
project(simple_arm_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_control.py scripts/check_gripper.py DESTINATION lib/${PROJECT_NAME})

ament_package()
