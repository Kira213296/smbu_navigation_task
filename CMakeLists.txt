cmake_minimum_required(VERSION 3.8)
project(nav_mission)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/single_goal.py
  scripts/waypoint_mission.py
  scripts/ground_truth_tf.py
  scripts/wait_nav_and_run_single_goal.sh
  scripts/wait_nav_and_run_waypoints.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/nav_utils.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  docs
  launch
  patches
  results
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
