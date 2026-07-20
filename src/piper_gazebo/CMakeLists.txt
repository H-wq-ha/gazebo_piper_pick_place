cmake_minimum_required(VERSION 3.8)
project(piper_gazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(trajectory_msgs REQUIRED)

# ── 自定义服务接口 ────────────────────────────────────────────
rosidl_generate_interfaces(piper_gazebo
  "srv/AttachDetach.srv"
  DEPENDENCIES geometry_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
  piper_gazebo rosidl_typesupport_cpp
)

# ── Gazebo WorldPlugin: link_attacher ────────────────────────
add_library(piper_link_attacher SHARED src/link_attacher_plugin.cpp)
target_include_directories(piper_link_attacher PRIVATE
  ${gazebo_dev_INCLUDE_DIRS}
)
target_link_libraries(piper_link_attacher
  ${gazebo_ros_LIBRARIES}
  ${gazebo_dev_LIBRARIES}
  ${cpp_typesupport_target}
)
ament_target_dependencies(piper_link_attacher
  rclcpp
)

# ── pick-and-place 可执行文件 ─────────────────────────────────
add_executable(pick_and_place src/pick_and_place.cpp)
ament_target_dependencies(pick_and_place
  control_msgs
  gazebo_msgs
  geometry_msgs
  moveit_msgs
  moveit_ros_planning_interface
  rclcpp
  rclcpp_action
  trajectory_msgs
)
target_link_libraries(pick_and_place
  ${cpp_typesupport_target}
)

# ── 安装 ─────────────────────────────────────────────────────
install(
  TARGETS piper_link_attacher pick_and_place
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config worlds srv
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
