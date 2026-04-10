cmake_minimum_required(VERSION 3.5)
project(jeeves_navigation)

find_package(ament_cmake REQUIRED)
find_package(nav2_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(jeeves_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)

include_directories(
  include
)

set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  geometry_msgs
  sensor_msgs
  nav2_msgs
  nav_msgs
  behaviortree_cpp_v3
  tf2
  tf2_ros
  tf2_geometry_msgs
  std_msgs
  std_srvs
  nav2_util
  jeeves_msgs
  nav2_behavior_tree
)

add_library(jeeves_nav2_path_longer_on_approach SHARED plugins/decorator/jeeves_path_longer_on_approach.cpp)
add_library(jeeves_nav2_flash_leds SHARED plugins/action/flash_led_service.cpp)
add_library(jeeves_nav2_tick_while_running SHARED plugins/decorator/tick_while_running.cpp)
add_library(jeeves_nav2_is_path_valid_condition SHARED plugins/condition/jeeves_is_path_valid_condition.cpp)


list(APPEND plugin_libs jeeves_nav2_path_longer_on_approach)
list(APPEND plugin_libs jeeves_nav2_flash_leds)
list(APPEND plugin_libs jeeves_nav2_tick_while_running)
list(APPEND plugin_libs jeeves_nav2_is_path_valid_condition)

foreach(bt_plugin ${plugin_libs})
  ament_target_dependencies(${bt_plugin} ${dependencies})
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
endforeach()

install(TARGETS ${plugin_libs}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY
  launch
  params
  rviz2
  DESTINATION share/${PROJECT_NAME})

ament_package()
