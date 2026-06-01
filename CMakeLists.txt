cmake_minimum_required(VERSION 3.8)
project(sauvc_task2_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)

add_executable(task2_bt_executor
  src/bt_executor_main.cpp
  src/dive_to_depth.cpp
  src/search_target_zone.cpp
  src/select_target_drum.cpp
  src/align_above_drum.cpp
  src/drop_ball.cpp
  src/verify_ball_dropped.cpp
)

target_include_directories(task2_bt_executor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(task2_bt_executor
  rclcpp
  std_msgs
  geometry_msgs
  behaviortree_cpp
)

install(TARGETS task2_bt_executor
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/mock_target_arena_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  bt_trees
  config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  resource/${PROJECT_NAME}
  DESTINATION share/ament_index/resource_index/packages
)

ament_package()
