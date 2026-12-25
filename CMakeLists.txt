cmake_minimum_required(VERSION 3.8)
project(patrol_bt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

# One executable: the BT executor and the five custom leaf nodes.
# The official Nav2 BT nodes are not linked here; they are loaded at runtime
# with BT::BehaviorTreeFactory::registerFromPlugin() from
# /opt/ros/humble/lib/libnav2_navigate_to_pose_action_bt_node.so and
# /opt/ros/humble/lib/libnav2_navigate_through_poses_action_bt_node.so.
add_executable(patrol_bt_node
  src/patrol_bt_node.cpp
  src/bt_nodes.cpp
)
target_include_directories(patrol_bt_node PRIVATE include)
target_compile_features(patrol_bt_node PRIVATE cxx_std_17)
ament_target_dependencies(patrol_bt_node
  rclcpp
  rclcpp_action
  behaviortree_cpp_v3
  geometry_msgs
  nav_msgs
  std_msgs
  nav2_msgs
  ament_index_cpp
)

install(TARGETS patrol_bt_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY behavior_trees maps config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
