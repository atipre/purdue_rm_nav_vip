cmake_minimum_required(VERSION 3.16)
project(prm_sentry_bringup)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(prm_sentry_sim REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
ament_python_install_package(${PROJECT_NAME})
set(MAZE_WORLD "${prm_sentry_sim_DIR}/../worlds/turtlebot4_maze.sdf")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${MAZE_WORLD}"
  "${CMAKE_CURRENT_SOURCE_DIR}/prm_sentry_bringup/maze_map.py")
execute_process(COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/prm_sentry_bringup/maze_map.py
  --world ${MAZE_WORLD} --out-dir ${CMAKE_CURRENT_BINARY_DIR}/maps
  RESULT_VARIABLE MAP_RESULT)
if(NOT MAP_RESULT EQUAL 0)
  message(FATAL_ERROR "Maze occupancy map generation failed")
endif()
install(DIRECTORY launch config behavior_trees rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/maps DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(maze_map test/test_maze_map.py)
  ament_add_pytest_test(launch_assembly test/test_launch.py
    APPEND_ENV ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_logs)
  ament_add_pytest_test(localization_workflow test/test_workflow.py)
  ament_add_pytest_test(readiness_policy test/test_readiness.py
    APPEND_ENV ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_ros_logs)
endif()
ament_package()
