cmake_minimum_required(VERSION 3.8)
project(simple_arm_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch worlds textures DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/make_marker.py scripts/check_sim.py scripts/check_grasp.py scripts/make_tictactoe_world.py
        scripts/check_tictactoe_world.py DESTINATION lib/${PROJECT_NAME})

ament_package()
