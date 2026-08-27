cmake_minimum_required(VERSION 3.8)
project(my_piper_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Attach.srv"
)

add_library(
  attach_detach_plugin SHARED
  src/attach_detach_plugin.cpp
)

target_include_directories(
  attach_detach_plugin
  PRIVATE
  ${GAZEBO_INCLUDE_DIRS}
)

target_link_directories(
  attach_detach_plugin
  PRIVATE
  ${GAZEBO_LIBRARY_DIRS}
)

ament_target_dependencies(
  attach_detach_plugin
  rclcpp
  gazebo_ros
)

rosidl_get_typesupport_target(
  cpp_typesupport_target
  ${PROJECT_NAME}
  rosidl_typesupport_cpp
)

target_link_libraries(
  attach_detach_plugin
  ${GAZEBO_LIBRARIES}
  "${cpp_typesupport_target}"
)

ament_export_dependencies(
  rosidl_default_runtime
)


add_executable(
  moveit_demo
  src/moveit_demo.cpp
)

ament_target_dependencies(
  moveit_demo
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
)

add_executable(
  pick_and_place
  src/pick_and_place.cpp
)

ament_target_dependencies(
  pick_and_place
  rclcpp
  moveit_ros_planning_interface
  moveit_msgs
  geometry_msgs
  rclcpp_action
  control_msgs
  trajectory_msgs
)

target_link_libraries(
  pick_and_place
  "${cpp_typesupport_target}"
)

install(
  TARGETS moveit_demo pick_and_place
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY 
  config 
  launch
  worlds 
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS attach_detach_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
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

ament_package()
