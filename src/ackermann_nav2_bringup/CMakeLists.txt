cmake_minimum_required(VERSION 3.8)
project(ackermann_nav2_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_bt_navigator REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)

# Lane goal rules without ROS: the course position decision, the path ending at the goal and bay
# parking (bays of the lane map, hand-over pose, path into the bay, parked check; unit tested on
# their own).
add_library(${PROJECT_NAME}_lane_goal STATIC
  src/course_position_status.cpp
  src/end_path_at_goal.cpp
  src/bay_parking.cpp
  src/park_path_check.cpp)
set_target_properties(${PROJECT_NAME}_lane_goal PROPERTIES POSITION_INDEPENDENT_CODE ON)
# The path search runs while the tree waits. Built without a build type (plain colcon build) the way
# out over the whole road takes 3.4 s, longer than a course status may be old (3.0 s); with -O2 0.6 s.
if(NOT CMAKE_BUILD_TYPE)
  set_source_files_properties(src/bay_parking.cpp src/park_path_check.cpp
    PROPERTIES COMPILE_OPTIONS -O2)
endif()
target_include_directories(${PROJECT_NAME}_lane_goal PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_lane_goal nlohmann_json::nlohmann_json)

# Behaviour tree nodes of the lane trees (bt_navigator plugin_lib_names: ackermann_lane_goal_bt_nodes):
# CoursePositionConfirmed, HoldGoalInFrame, EndPathAtGoal; BayGoal, BayParkingPath, ParkedInBay,
# BayExit, OncomingLaneFree, BayPathBlocked.
add_library(ackermann_lane_goal_bt_nodes SHARED
  src/plugins/bay_parking_nodes.cpp
  src/plugins/course_position_confirmed_condition.cpp
  src/plugins/end_path_at_goal_action.cpp
  src/plugins/hold_goal_in_frame_action.cpp
  src/plugins/register_lane_goal_bt_nodes.cpp)
target_link_libraries(ackermann_lane_goal_bt_nodes ${PROJECT_NAME}_lane_goal)
target_compile_definitions(ackermann_lane_goal_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(ackermann_lane_goal_bt_nodes
  rclcpp std_msgs geometry_msgs nav_msgs nav2_msgs tf2 tf2_ros tf2_geometry_msgs behaviortree_cpp
  nav2_behavior_tree)

# NavigateToPose navigator with the error message in the result (lane sessions).
add_library(ackermann_navigate_to_pose_navigator SHARED src/navigate_to_pose_with_error_msg.cpp
  src/controller_error_text.cpp)
target_include_directories(ackermann_navigate_to_pose_navigator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ackermann_navigate_to_pose_navigator
  rclcpp rclcpp_lifecycle behaviortree_cpp nav2_behavior_tree nav2_bt_navigator nav2_core
  nav2_util nav2_msgs pluginlib rcl_interfaces)
pluginlib_export_plugin_description_file(nav2_core navigator_plugins.xml)

# The bay parking goal checker (stop_distance_goal_checker.hpp): reached within the tolerance plus
# the run-on at the odometry speed (controller_server goal_checker_plugins: park_goal_checker).
add_library(ackermann_stop_distance_goal_checker SHARED src/stop_distance_goal_checker.cpp)
target_include_directories(ackermann_stop_distance_goal_checker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ackermann_stop_distance_goal_checker
  rclcpp rclcpp_lifecycle geometry_msgs nav2_core nav2_costmap_2d nav2_util pluginlib)
pluginlib_export_plugin_description_file(nav2_core goal_checker_plugins.xml)

# The bay parking controller (park_path_controller.hpp): Regulated Pure Pursuit whose yaw rate,
# driving forward, belongs to the measured speed (controller_server controller_plugins: ParkPath).
add_library(ackermann_park_path_controller SHARED src/park_path_controller.cpp)
target_include_directories(ackermann_park_path_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ackermann_park_path_controller
  rclcpp geometry_msgs nav2_core nav2_regulated_pure_pursuit_controller pluginlib)
pluginlib_export_plugin_description_file(nav2_core controller_plugins.xml)

# The collision monitor's steering adapter (monitor_steering_adapter.hpp): the monitor sees the
# true yaw rate and limits the speed only. A component (composed Nav2) and an executable.
add_library(ackermann_monitor_steering_adapter SHARED src/monitor_steering_adapter.cpp)
target_include_directories(ackermann_monitor_steering_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ackermann_monitor_steering_adapter
  rclcpp rclcpp_components geometry_msgs)
rclcpp_components_register_node(ackermann_monitor_steering_adapter
  PLUGIN "ackermann_nav2_bringup::MonitorSteeringAdapter"
  EXECUTABLE monitor_steering_adapter)

# The blind-zone hold (blind_zone_hold.hpp): bearings of an object seen close and then blind are
# held at their last range as an extra obstacle source. The rule without ROS (unit tests, replay),
# and the node as a component (composed Nav2) and an executable.
add_library(${PROJECT_NAME}_blind_zone_hold_rule STATIC src/blind_zone_hold.cpp)
set_target_properties(${PROJECT_NAME}_blind_zone_hold_rule PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_blind_zone_hold_rule PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
add_library(ackermann_blind_zone_hold SHARED src/blind_zone_hold_node.cpp)
target_link_libraries(ackermann_blind_zone_hold ${PROJECT_NAME}_blind_zone_hold_rule)
ament_target_dependencies(ackermann_blind_zone_hold rclcpp rclcpp_components sensor_msgs)
rclcpp_components_register_node(ackermann_blind_zone_hold
  PLUGIN "ackermann_nav2_bringup::BlindZoneHoldNode"
  EXECUTABLE blind_zone_hold)

install(TARGETS ${PROJECT_NAME}_lane_goal ackermann_lane_goal_bt_nodes
  ackermann_navigate_to_pose_navigator ackermann_stop_distance_goal_checker
  ackermann_park_path_controller ackermann_monitor_steering_adapter
  ${PROJECT_NAME}_blind_zone_hold_rule ackermann_blind_zone_hold
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/route_plan_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # Status parsing and decision, the path ending at the goal: no ROS graph.
  foreach(t test_course_position_status test_end_path_at_goal test_bay_parking
      test_park_path_check)
    ament_add_gtest(${t} test/${t}.cpp)
    if(TARGET ${t})
      target_link_libraries(${t} ${PROJECT_NAME}_lane_goal)
    endif()
  endforeach()
  foreach(t test_bay_parking test_park_path_check)
    if(TARGET ${t})
      target_compile_definitions(${t} PRIVATE
        HALL_LANE_MAP="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/lane_map_hall.json")
    endif()
  endforeach()

  # The two nodes loaded from the plugin library, in small trees and in the package's lane trees
  # (Nav2's control nodes and conditions, stand-ins for its action nodes), with fake status
  # messages on a ROS graph of the test's own and a TF buffer filled by hand; the error message
  # the navigator takes from the blackboard.
  ament_add_gtest(test_lane_goal_bt_nodes test/test_lane_goal_bt_nodes.cpp TIMEOUT 120)
  if(TARGET test_lane_goal_bt_nodes)
    target_link_libraries(test_lane_goal_bt_nodes ${PROJECT_NAME}_lane_goal
      ackermann_navigate_to_pose_navigator)
    ament_target_dependencies(test_lane_goal_bt_nodes
      rclcpp rclcpp_lifecycle std_msgs geometry_msgs nav_msgs nav2_msgs tf2 tf2_ros
      behaviortree_cpp nav2_behavior_tree nav2_bt_navigator nav2_core nav2_util pluginlib)
    add_dependencies(test_lane_goal_bt_nodes ackermann_lane_goal_bt_nodes)
    target_compile_definitions(test_lane_goal_bt_nodes PRIVATE
      LANE_GOAL_BT_NODES_LIB="$<TARGET_FILE:ackermann_lane_goal_bt_nodes>"
      TREE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees"
      HALL_LANE_MAP="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/lane_map_hall.json")
  endif()

  # The controller server's reason in the goal's result (controller_error_from_rosout): the choice
  # of the line (no ROS graph); and the navigator with Nav2's own FollowPath node, a stand-in
  # controller server that logs and aborts, and /rosout between them, on a ROS domain of its own
  # (71, this machine only).
  ament_add_gtest(test_controller_error_text test/test_controller_error_text.cpp)
  if(TARGET test_controller_error_text)
    target_link_libraries(test_controller_error_text ackermann_navigate_to_pose_navigator)
  endif()
  ament_add_gtest(test_controller_error_navigator test/test_controller_error_navigator.cpp
    TIMEOUT 120
    ENV ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=
    APPEND_LIBRARY_DIRS "${CMAKE_CURRENT_BINARY_DIR}")   # the lane trees' own nodes
  if(TARGET test_controller_error_navigator)
    add_dependencies(test_controller_error_navigator ackermann_lane_goal_bt_nodes)
    target_link_libraries(test_controller_error_navigator ackermann_navigate_to_pose_navigator)
    ament_target_dependencies(test_controller_error_navigator
      rclcpp rclcpp_lifecycle geometry_msgs nav2_bt_navigator nav2_core nav2_msgs nav2_util tf2_ros)
  endif()

  # The bay parking goal checker: the rule with poses and speeds set by hand and its parameters
  # read from a lifecycle node; and, without linking the library, the class loaded by name through
  # pluginlib from the installed plugin description (install space on the path even when it is not
  # sourced). Both on a ROS domain of their own (74, this machine only); nothing is published.
  ament_add_gtest(test_stop_distance_goal_checker test/test_stop_distance_goal_checker.cpp
    TIMEOUT 60
    ENV ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=)
  if(TARGET test_stop_distance_goal_checker)
    target_link_libraries(test_stop_distance_goal_checker ackermann_stop_distance_goal_checker)
    ament_target_dependencies(test_stop_distance_goal_checker
      rclcpp rclcpp_lifecycle geometry_msgs nav2_core nav2_costmap_2d)
  endif()
  ament_add_gtest(test_stop_distance_goal_checker_plugin
    test/test_stop_distance_goal_checker_plugin.cpp
    TIMEOUT 60
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    ENV ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=)
  if(TARGET test_stop_distance_goal_checker_plugin)
    ament_target_dependencies(test_stop_distance_goal_checker_plugin
      rclcpp rclcpp_lifecycle geometry_msgs nav2_core nav2_costmap_2d pluginlib)
  endif()

  # The bay parking controller: the rule, and its command against Regulated Pure Pursuit's own on
  # the same pose, path and costmap, forward and in reverse; both loaded by name through
  # pluginlib. And ParkPathCheck against Regulated Pure Pursuit's collision check. A ROS domain of
  # its own (76, this machine only).
  ament_add_gtest(test_park_path_controller test/test_park_path_controller.cpp
    TIMEOUT 60
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    ENV ROS_DOMAIN_ID=76 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=)
  if(TARGET test_park_path_controller)
    target_include_directories(test_park_path_controller PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(test_park_path_controller ${PROJECT_NAME}_lane_goal)   # ParkPathCheck
    ament_target_dependencies(test_park_path_controller
      rclcpp rclcpp_lifecycle geometry_msgs nav_msgs nav2_core nav2_costmap_2d
      nav2_regulated_pure_pursuit_controller pluginlib tf2_ros)
  endif()

  # The same controller in Nav2's controller server when the odometry stops: how the goal ends and
  # what is commanded until then. The same ROS domain (76); the tests run one after the other.
  find_package(nav2_controller REQUIRED)
  find_package(rclcpp_action REQUIRED)
  ament_add_gtest(test_park_path_odometry_stops test/test_park_path_odometry_stops.cpp
    TIMEOUT 120
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    ENV ROS_DOMAIN_ID=76 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=)
  if(TARGET test_park_path_odometry_stops)
    target_include_directories(test_park_path_odometry_stops PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_compile_definitions(test_park_path_odometry_stops PRIVATE
      CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
    ament_target_dependencies(test_park_path_odometry_stops
      rclcpp rclcpp_action geometry_msgs nav_msgs nav2_controller nav2_msgs
      nav2_regulated_pure_pursuit_controller tf2_ros)
  endif()

  # The adapter's two mappings (no ROS graph), and the node between a stand-in monitor that
  # halves both components and the test on a ROS domain of its own (72, this machine only).
  ament_add_gtest(test_monitor_steering test/test_monitor_steering.cpp)
  if(TARGET test_monitor_steering)
    target_include_directories(test_monitor_steering PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()
  ament_add_gtest(test_monitor_steering_adapter test/test_monitor_steering_adapter.cpp
    TIMEOUT 60
    ENV ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=)
  if(TARGET test_monitor_steering_adapter)
    target_link_libraries(test_monitor_steering_adapter ackermann_monitor_steering_adapter)
    ament_target_dependencies(test_monitor_steering_adapter rclcpp geometry_msgs)
  endif()
  # Consistency with the drive's own mapping: px4_bringup's header from the source tree (the
  # package does not install it); left out where that tree is not beside this package.
  set(ROVER_MANUAL_MAPPING_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../px4_bringup/include)
  if(TARGET test_monitor_steering AND
      EXISTS ${ROVER_MANUAL_MAPPING_DIR}/px4_bringup/rover_manual_mapping.hpp)
    target_include_directories(test_monitor_steering PRIVATE ${ROVER_MANUAL_MAPPING_DIR})
    target_compile_definitions(test_monitor_steering PRIVATE HAVE_ROVER_MANUAL_MAPPING=1)
  endif()

  # The blind-zone hold: the rule with synthetic scans (no ROS graph), the node on a ROS domain of
  # its own (73, this machine only), and the replay tool for recorded scans (not installed).
  ament_add_gtest(test_blind_zone_hold test/test_blind_zone_hold.cpp)
  if(TARGET test_blind_zone_hold)
    target_link_libraries(test_blind_zone_hold ${PROJECT_NAME}_blind_zone_hold_rule)
  endif()
  ament_add_gtest(test_blind_zone_hold_node test/test_blind_zone_hold_node.cpp
    TIMEOUT 60
    ENV ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=)
  if(TARGET test_blind_zone_hold_node)
    target_link_libraries(test_blind_zone_hold_node ackermann_blind_zone_hold)
    ament_target_dependencies(test_blind_zone_hold_node rclcpp sensor_msgs)
  endif()
  add_executable(blind_zone_replay test/blind_zone_replay.cpp)
  target_link_libraries(blind_zone_replay ${PROJECT_NAME}_blind_zone_hold_rule)

  # The launch file's lane-session settings and the tree copies for lane_controller:=frenet.
  ament_add_pytest_test(test_nav2_bringup_launch test/test_nav2_bringup_launch.py)

  # The speed profile argument (speed_params): which nodes get which values, with and without
  # it. launch_setup looks up this package's share directory, so the install space goes on the
  # path even when it is not sourced.
  ament_add_pytest_test(test_speed_params_launch test/test_speed_params_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # The blind-zone hold in every launch variant, and its sources in both parameter files.
  ament_add_pytest_test(test_blind_zone_hold_launch test/test_blind_zone_hold_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # The adapter's place in the command chain (monitor_speed_only), both variants.
  ament_add_pytest_test(test_monitor_steering_launch test/test_monitor_steering_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # Bay parking (bay_parking): off = the same nodes, parameters and trees as without it; on = the
  # parking tree with the lane map, ParkPath and its goal checker; refused without what it needs.
  ament_add_pytest_test(test_bay_parking_launch test/test_bay_parking_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # The controller server's own log level (controller_log_level): empty = as before; set = only
  # the controller server gets the extra --log-level.
  ament_add_pytest_test(test_controller_log_level_launch test/test_controller_log_level_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # controller_error_from_rosout: on in simulator sessions on lanes only.
  ament_add_pytest_test(test_controller_error_launch test/test_controller_error_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # Free driving (no lanes): marks beside the rover are erased only where the body stands, the
  # margin is a cost, the controller checks the body; who gets that overlay.
  ament_add_pytest_test(test_free_drive_launch test/test_free_drive_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # The drive mode (drive_mode manual / speed_rate): FollowLane's angular output and the
  # monitor's chain for each, nothing else changed.
  ament_add_pytest_test(test_drive_mode_launch test/test_drive_mode_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )
endif()

ament_export_include_directories(include)
ament_package()
