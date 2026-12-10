cmake_minimum_required(VERSION 3.8)
project(robot_move)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(robot_move_interfaces REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(xacro REQUIRED)
find_package(robot_gripper REQUIRED)
find_package(moveit_robot_setup REQUIRED)

#---------------------------------------------------------------------------
# Configuration module: pure helpers + ROS parameter loading.
# It is a library so unit tests can link it without running the full node.
#---------------------------------------------------------------------------
add_library(robot_move_config STATIC src/config.cpp)
target_include_directories(robot_move_config PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(robot_move_config
  rclcpp
  geometry_msgs
  tf2
)

#---------------------------------------------------------------------------
# Scene manager: wraps MoveIt's PlanningSceneInterface.
#---------------------------------------------------------------------------
add_library(robot_move_scene_manager STATIC src/scene_manager.cpp)
target_include_directories(robot_move_scene_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(robot_move_scene_manager
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  moveit_msgs
  shape_msgs
)

#---------------------------------------------------------------------------
# Motion executor: planning/execution with Pilz + OMPL fallback.
#---------------------------------------------------------------------------
add_library(robot_move_motion_executor STATIC src/motion_executor.cpp)
target_include_directories(robot_move_motion_executor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(robot_move_motion_executor
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  moveit_msgs
)
target_link_libraries(robot_move_motion_executor robot_move_config)

#---------------------------------------------------------------------------
# Task layer: one implementation of the pick-and-place sequence, shared by
# the one-shot demo and the action server.
#---------------------------------------------------------------------------
add_library(robot_move_task STATIC src/pick_place_task.cpp)
target_include_directories(robot_move_task PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(robot_move_task
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
)
target_link_libraries(robot_move_task
  robot_move_config
  robot_move_motion_executor
  robot_move_scene_manager
)

#---------------------------------------------------------------------------
# One-shot application executable.
#---------------------------------------------------------------------------
add_executable(robot_move_execute src/robot_move_source.cpp)
target_include_directories(robot_move_execute PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(robot_move_execute
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  shape_msgs
  tf2
  moveit_robot_setup
)
target_link_libraries(robot_move_execute
  robot_move_config
  robot_move_scene_manager
  robot_move_motion_executor
  robot_move_task
)

#---------------------------------------------------------------------------
# Action server executable: the long-running task-level interface.
#---------------------------------------------------------------------------
add_executable(pick_place_server src/pick_place_server.cpp)
target_include_directories(pick_place_server PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(pick_place_server
  rclcpp
  rclcpp_action
  robot_move_interfaces
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  diagnostic_msgs
  tf2_ros
  tf2_geometry_msgs
)
target_link_libraries(pick_place_server
  robot_move_config
  robot_move_scene_manager
  robot_move_motion_executor
  robot_move_task
)

install(TARGETS
  robot_move_execute
  pick_place_server
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY worlds launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_config test/test_config.cpp)
  target_include_directories(test_config PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_config
    rclcpp
    geometry_msgs
    tf2
  )
  target_link_libraries(test_config robot_move_config)

  ament_add_gtest(test_task test/test_task.cpp)
  target_include_directories(test_task PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_task
    rclcpp
    moveit_ros_planning_interface
    geometry_msgs
  )
  target_link_libraries(test_task robot_move_task)
endif()

ament_package()
