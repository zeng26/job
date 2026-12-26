cmake_minimum_required(VERSION 3.10)
project(stereo_imu_ros2 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(stereo_imu_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)

set(SIP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../..")

add_executable(dataset_publisher_node src/dataset_publisher_node.cpp)
target_include_directories(dataset_publisher_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${SIP_ROOT}/capture/include"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(dataset_publisher_node ${OpenCV_LIBS})
ament_target_dependencies(dataset_publisher_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  diagnostic_msgs
  tf2_ros
  stereo_imu_msgs
)

add_executable(pair_diagnostics_node src/pair_diagnostics_node.cpp)
target_include_directories(pair_diagnostics_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${SIP_ROOT}/sync/include"
)
ament_target_dependencies(pair_diagnostics_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  diagnostic_msgs
  tf2_ros
  stereo_imu_msgs
)

add_executable(w17_qos_bench_node src/w17_qos_bench_node.cpp)
target_include_directories(w17_qos_bench_node PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${SIP_ROOT}/capture/include"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(w17_qos_bench_node ${OpenCV_LIBS})
ament_target_dependencies(w17_qos_bench_node
  rclcpp
  sensor_msgs
)

install(TARGETS
  dataset_publisher_node
  pair_diagnostics_node
  w17_qos_bench_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch/ config/
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
