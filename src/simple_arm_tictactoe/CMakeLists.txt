cmake_minimum_required(VERSION 3.8)
project(simple_arm_tictactoe)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_reach.py scripts/check_move.py scripts/check_board.py scripts/board_reader.py scripts/play.py scripts/check_game.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/board.py scripts/mover.py scripts/board_vision.py scripts/game.py scripts/match.py scripts/stack.py DESTINATION lib/${PROJECT_NAME})   # imported by the scripts next to it

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_game test/test_game.py)
endif()

ament_package()
