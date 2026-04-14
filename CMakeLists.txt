cmake_minimum_required(VERSION 3.11)
project(rm_decision_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(include)

set(interface_files
  "action/BuffMode.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${interface_files}
  DEPENDENCIES action_msgs service_msgs
)

set(ros_dependencies
  rclcpp
  rclcpp_action
  rclcpp_components
  std_msgs
  geometry_msgs
  nav2_msgs
  behaviortree_cpp
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
)

# ===== 自定义行为树节点源文件 =====
set(BT_NODE_SOURCES
  src/sentry_decision/topics2blackboard.cpp
  src/sentry_decision/nav2pose.cpp
  src/sentry_decision/chassis_type_publisher.cpp
  src/sentry_decision/attack.cpp
  src/sentry_decision/buff_mode_client.cpp
  src/sentry_decision/is_in_position.cpp
  # Aurora-ujs 条件节点
  src/sentry_decision/condition/is_situation_check.cpp
  src/sentry_decision/condition/is_game_status.cpp
  src/sentry_decision/condition/is_status_ok.cpp
  src/sentry_decision/condition/is_detect_enemy.cpp
  src/sentry_decision/condition/is_attacked.cpp
)

# 共享库
set(bt_library_target ${PROJECT_NAME}_bt_nodes)

add_library(${bt_library_target} SHARED
  ${BT_NODE_SOURCES}
)

target_include_directories(${bt_library_target} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${bt_library_target} ${ros_dependencies})
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${bt_library_target} ${cpp_typesupport_target})

# 可执行文件
add_executable(tree_exec_node
  src/sentry_decision/main.cpp
  ${BT_NODE_SOURCES}
)

target_include_directories(tree_exec_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(tree_exec_node ${ros_dependencies})
target_link_libraries(tree_exec_node ${cpp_typesupport_target})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_is_situation_check
    test/test_is_situation_check.cpp
    src/sentry_decision/condition/is_situation_check.cpp
  )
  target_include_directories(test_is_situation_check PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  ament_target_dependencies(test_is_situation_check
    rclcpp
    behaviortree_cpp
  )
endif()

# ===== 安装 =====
install(TARGETS ${bt_library_target}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS tree_exec_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config behavior_tree
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
