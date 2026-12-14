cmake_minimum_required(VERSION 3.8)
project(simple_arm_tictactoe)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_reach.py scripts/check_move.py scripts/check_board.py scripts/board_reader.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/board.py scripts/mover.py scripts/board_vision.py DESTINATION lib/${PROJECT_NAME})   # imported by the scripts next to it

ament_package()
