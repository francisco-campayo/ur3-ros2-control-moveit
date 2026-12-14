cmake_minimum_required(VERSION 3.8)
project(ur_moveit_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(ur3_cell_interfaces REQUIRED)

add_executable(move_arm src/move_arm.cpp)
target_compile_features(move_arm PUBLIC cxx_std_17)
target_include_directories(move_arm PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(move_arm
  rclcpp
  moveit_ros_planning_interface
  geometry_msgs
  moveit_msgs
  shape_msgs
)

add_executable(scene_loader src/scene_loader.cpp)
target_compile_features(scene_loader PUBLIC cxx_std_17)
ament_target_dependencies(scene_loader
  rclcpp
  moveit_msgs
  shape_msgs
  geometry_msgs
)

add_executable(vacuum_gripper src/vacuum_gripper.cpp)
target_compile_features(vacuum_gripper PUBLIC cxx_std_17)
ament_target_dependencies(vacuum_gripper
  rclcpp
  std_msgs
  std_srvs
)

add_executable(pick_place src/pick_place.cpp)
target_compile_features(pick_place PUBLIC cxx_std_17)
target_include_directories(pick_place PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(pick_place
  rclcpp
  moveit_core
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  std_srvs
  trajectory_msgs
  ur3_cell_interfaces
)

install(TARGETS
  move_arm
  scene_loader
  vacuum_gripper
  pick_place
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
