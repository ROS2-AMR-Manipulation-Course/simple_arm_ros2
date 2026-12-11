cmake_minimum_required(VERSION 3.8)
project(simple_arm_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/generate_collision_matrix.py scripts/check_moveit.py scripts/moveit_helper.py scripts/check_planning.py scripts/check_ik.py scripts/check_cartesian.py scripts/go_a_b_home.py scripts/check_scripting.py scripts/check_gripper_moveit.py scripts/regenerate_matrix.sh scripts/run_all_checks.sh
  DESTINATION lib/${PROJECT_NAME})

ament_package()
