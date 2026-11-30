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
find_package(behaviortree_cpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(jeeves_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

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
  behaviortree_cpp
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

# Theta* global planner plugin (formerly the jeeves_theta_star_planner package).
# The library keeps its old name so the pluginlib class
# "jeeves_theta_star_planner/ThetaStarPlanner" in nav2.yaml still resolves.
set(theta_star_dependencies
  builtin_interfaces
  nav2_core
  nav2_costmap_2d
  nav2_msgs
  nav2_util
  pluginlib
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  tf2_ros
)

add_library(jeeves_theta_star_planner SHARED
  jeeves_theta_star_planner/src/theta_star.cpp
  jeeves_theta_star_planner/src/theta_star_planner.cpp
)
target_include_directories(jeeves_theta_star_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/jeeves_theta_star_planner/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(jeeves_theta_star_planner ${theta_star_dependencies})
target_compile_options(jeeves_theta_star_planner PRIVATE -O3)
target_compile_definitions(jeeves_theta_star_planner PUBLIC "PLUGINLIB_DISABLE_BOOST_FUNCTIONS")

pluginlib_export_plugin_description_file(nav2_core jeeves_theta_star_planner/theta_star_planner.xml)

install(TARGETS jeeves_theta_star_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY jeeves_theta_star_planner/include/
  DESTINATION include/)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_theta_star jeeves_theta_star_planner/test/test_theta_star.cpp)
  ament_target_dependencies(test_theta_star ${theta_star_dependencies})
  target_link_libraries(test_theta_star jeeves_theta_star_planner)
endif()

# Temporal decay obstacle costmap layer (formerly the temporal_decay_obstacle_layer
# package). The library keeps its old name so plugins.xml and the
# "temporal_decay_obstacle_layer::TemporalObstacleLayer" entry in nav2.yaml still resolve.
set(temporal_decay_dependencies
  nav2_costmap_2d
  rclcpp
  sensor_msgs
  pluginlib
  geometry_msgs
  tf2_geometry_msgs
  tf2_sensor_msgs
)

add_library(temporal_decay_obstacle_layer_lib SHARED
  temporal_decay_obstacle_layer/src/temporal_obstacle_layer.cpp
)
target_include_directories(temporal_decay_obstacle_layer_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/temporal_decay_obstacle_layer/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(temporal_decay_obstacle_layer_lib ${temporal_decay_dependencies})
target_compile_options(temporal_decay_obstacle_layer_lib PRIVATE -O3 -march=native)

pluginlib_export_plugin_description_file(nav2_costmap_2d temporal_decay_obstacle_layer/plugins.xml)

install(TARGETS temporal_decay_obstacle_layer_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY temporal_decay_obstacle_layer/include/
  DESTINATION include/)

install(DIRECTORY temporal_decay_obstacle_layer/config/
  DESTINATION share/${PROJECT_NAME}/temporal_decay_obstacle_layer/config)

if(BUILD_TESTING)
  ament_add_gtest(test_temporal_obstacle_layer
    temporal_decay_obstacle_layer/test/test_temporal_obstacle_layer.cpp)
  target_link_libraries(test_temporal_obstacle_layer temporal_decay_obstacle_layer_lib)
  find_package(nav2_util REQUIRED)
  find_package(tf2_ros REQUIRED)
  ament_target_dependencies(test_temporal_obstacle_layer nav2_costmap_2d nav2_util rclcpp sensor_msgs tf2_ros)
endif()

# NavFn global planner plugin with path caching (formerly the jeeves_navfn_planner
# package). The library keeps its old name so the pluginlib class
# "jeeves_navfn_planner/NavfnPlanner" in nav2.yaml still resolves.
set(navfn_dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  std_msgs
  visualization_msgs
  nav2_util
  nav2_msgs
  nav_msgs
  geometry_msgs
  builtin_interfaces
  tf2_ros
  nav2_costmap_2d
  nav2_core
  pluginlib
)

add_library(jeeves_navfn_planner SHARED
  jeeves_navfn_planner/src/navfn_planner.cpp
  jeeves_navfn_planner/src/navfn.cpp
)
target_include_directories(jeeves_navfn_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/jeeves_navfn_planner/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(jeeves_navfn_planner ${navfn_dependencies})

pluginlib_export_plugin_description_file(nav2_core jeeves_navfn_planner/global_planner_plugin.xml)

install(TARGETS jeeves_navfn_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY jeeves_navfn_planner/include/
  DESTINATION include/)

if(BUILD_TESTING)
  foreach(navfn_test test_dynamic_parameters test_path_caching)
    ament_add_gtest(${navfn_test} jeeves_navfn_planner/test/${navfn_test}.cpp)
    ament_target_dependencies(${navfn_test} ${navfn_dependencies})
    target_link_libraries(${navfn_test} jeeves_navfn_planner)
  endforeach()
endif()

# Footprint repair global planner: wraps another planner (SmacPlanner2D) and repairs stretches of its
# plan where the robot's footprint, turned along the path, would overlap lethal cells.
set(footprint_repair_dependencies
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2
  tf2_ros
)

add_library(jeeves_footprint_repair_planner SHARED
  jeeves_footprint_repair_planner/src/footprint_repair.cpp
  jeeves_footprint_repair_planner/src/footprint_repair_planner.cpp
)
target_include_directories(jeeves_footprint_repair_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/jeeves_footprint_repair_planner/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(jeeves_footprint_repair_planner ${footprint_repair_dependencies})
target_compile_options(jeeves_footprint_repair_planner PRIVATE -O3)
target_compile_definitions(jeeves_footprint_repair_planner PUBLIC "PLUGINLIB_DISABLE_BOOST_FUNCTIONS")

pluginlib_export_plugin_description_file(nav2_core jeeves_footprint_repair_planner/footprint_repair_planner.xml)

# Offline repair of a plan (text map + path in, repaired path out), for tests and recorded plans.
add_executable(footprint_repair_tool
  jeeves_footprint_repair_planner/src/footprint_repair.cpp
  jeeves_footprint_repair_planner/tools/footprint_repair_tool.cpp
)
target_include_directories(footprint_repair_tool PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/jeeves_footprint_repair_planner/include)
target_compile_options(footprint_repair_tool PRIVATE -O3)

install(TARGETS jeeves_footprint_repair_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS footprint_repair_tool RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY jeeves_footprint_repair_planner/include/
  DESTINATION include/)

if(BUILD_TESTING)
  ament_add_gtest(test_footprint_repair jeeves_footprint_repair_planner/test/test_footprint_repair.cpp
    jeeves_footprint_repair_planner/src/footprint_repair.cpp)
  target_include_directories(test_footprint_repair PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/jeeves_footprint_repair_planner/include)
endif()

install(DIRECTORY
  launch
  params
  rviz2
  DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(jeeves_theta_star_planner temporal_decay_obstacle_layer_lib jeeves_navfn_planner jeeves_footprint_repair_planner)
ament_export_dependencies(${theta_star_dependencies} ${temporal_decay_dependencies} ${navfn_dependencies} ${footprint_repair_dependencies})
ament_package()
