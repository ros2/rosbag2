cmake_minimum_required(VERSION 3.20)
project(rosbag2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Windows supplies macros for min and max by default. We should only use min and max from stl
if(WIN32)
  add_definitions(-DNOMINMAX)
endif()

find_package(ament_cmake_ros REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosbag2_transport REQUIRED)

# Library for the Rosbag2 composable nodes
add_library(${PROJECT_NAME}_nodes
  src/rosbag2/composable_player.cpp
  src/rosbag2/composable_recorder.cpp
)
target_include_directories(${PROJECT_NAME}_nodes PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(${PROJECT_NAME}_nodes PUBLIC
  ament_cmake_ros_core::ament_ros_defaults
  rclcpp::rclcpp
  rosbag2_transport::rosbag2_transport
)
target_link_libraries(${PROJECT_NAME}_nodes PRIVATE
  rclcpp_components::component
)
# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(${PROJECT_NAME}_nodes PRIVATE "ROSBAG2_BUILDING_LIBRARY")

rclcpp_components_register_node(
  ${PROJECT_NAME}_nodes PLUGIN "rosbag2::Player" EXECUTABLE player)

rclcpp_components_register_node(
  ${PROJECT_NAME}_nodes PLUGIN "rosbag2::Recorder" EXECUTABLE recorder)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}_nodes
  EXPORT export_${PROJECT_NAME}_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Export modern CMake targets
ament_export_targets(export_${PROJECT_NAME}_nodes)
ament_export_dependencies(
  ament_cmake_ros_core
  rclcpp
  rosbag2_transport
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_index_cpp REQUIRED)
  find_package(composition_interfaces REQUIRED)
  find_package(rcpputils REQUIRED)
  find_package(rosbag2_cpp REQUIRED)
  find_package(rosbag2_interfaces REQUIRED)
  find_package(rosbag2_storage REQUIRED)
  find_package(rosbag2_test_common REQUIRED)
  find_package(test_msgs REQUIRED)

  ament_add_ros_isolated_gmock(test_composable_nodes
    test/rosbag2/test_composable_nodes.cpp
    TIMEOUT 180)
  if(TARGET test_composable_nodes)
    target_link_libraries(test_composable_nodes
      ament_cmake_ros_core::ament_ros_defaults
      ament_index_cpp::ament_index_cpp
      ${composition_interfaces_TARGETS}
      rclcpp::rclcpp
      rclcpp_components::component_manager
      rcpputils::rcpputils
      rosbag2_cpp::rosbag2_cpp
      rosbag2_interfaces::rosbag2_interfaces
      rosbag2_storage::rosbag2_storage
      rosbag2_test_common::rosbag2_test_common
      test_msgs::test_msgs
    )
  endif()
endif()

ament_package()
