cmake_minimum_required(VERSION 3.20)
project(rosbag2_performance_benchmarking)

option(ENABLE_ROSBAG2_BENCHMARK_TESTS "Enables rosbag2 performance benchmark tests" OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(MSVC)
  # benchmark_publishers.cpp instantiates rclcpp::Publisher<T> for 25 message
  # types, which exceeds the default object file section limit (C1128).
  add_compile_options(/bigobj)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rcutils REQUIRED)
find_package(rosbag2_compression REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rmw REQUIRED)
find_package(rosbag2_performance_benchmarking_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(writer_benchmark
  src/config_utils.cpp
  src/result_utils.cpp
  src/writer_benchmark.cpp
  src/msg_utils/helpers.cpp)

add_executable(benchmark_publishers
  src/benchmark_publishers.cpp
  src/config_utils.cpp
  src/msg_utils/helpers.cpp)

add_executable(results_writer
  src/config_utils.cpp
  src/result_utils.cpp
  src/results_writer.cpp)

target_link_libraries(writer_benchmark
  ament_cmake_ros_core::ament_ros_defaults
  rclcpp::rclcpp
  rosbag2_performance_benchmarking_msgs::rosbag2_performance_benchmarking_msgs
  sensor_msgs::sensor_msgs
  rosbag2_compression::rosbag2_compression
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
)

target_link_libraries(benchmark_publishers
  ament_cmake_ros_core::ament_ros_defaults
  rclcpp::rclcpp
  rosbag2_storage::rosbag2_storage
  rosbag2_performance_benchmarking_msgs::rosbag2_performance_benchmarking_msgs
  sensor_msgs::sensor_msgs
)

target_link_libraries(results_writer
  ament_cmake_ros_core::ament_ros_defaults
  rclcpp::rclcpp
  rosbag2_storage::rosbag2_storage
)

target_include_directories(writer_benchmark
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_include_directories(benchmark_publishers
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_include_directories(results_writer
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

install(TARGETS writer_benchmark benchmark_publishers results_writer
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_byte_producer
    test/test_byte_producer.cpp
    src/msg_utils/helpers.cpp)
  target_include_directories(test_byte_producer PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  target_link_libraries(test_byte_producer
    rclcpp::rclcpp
    rosbag2_performance_benchmarking_msgs::rosbag2_performance_benchmarking_msgs
    sensor_msgs::sensor_msgs)
endif()

if(BUILD_TESTING AND ENABLE_ROSBAG2_BENCHMARK_TESTS)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(launch_testing_ament_cmake)
  add_launch_test(
      test/benchmark_test.py
      TARGET rosbag2_benchmark_test
      ENV
      TIMEOUT 600
  )
endif()

ament_package()
