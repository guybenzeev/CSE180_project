cmake_minimum_required(VERSION 3.8)
project(search)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(navigation REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(search_core src/perception.cpp src/estimation.cpp src/scan_localizer.cpp)
target_include_directories(search_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(search_node src/search_node.cpp)
add_executable(search_replay src/search_replay.cpp)
target_link_libraries(search_replay search_core)
target_include_directories(search_node PRIVATE include)
target_link_libraries(search_node search_core navigation::navigator)
ament_target_dependencies(search_node
  builtin_interfaces geometry_msgs lifecycle_msgs nav2_msgs nav_msgs rclcpp rclcpp_action sensor_msgs tf2 tf2_geometry_msgs
  tf2_ros vision_msgs visualization_msgs)

install(TARGETS search_core search_node search_replay
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_perception test/test_perception.cpp)
  target_link_libraries(test_perception search_core)
  target_include_directories(test_perception PRIVATE include)
  ament_target_dependencies(test_perception visualization_msgs)
  ament_add_gtest(test_scan_localizer test/test_scan_localizer.cpp)
  target_link_libraries(test_scan_localizer search_core)
endif()

ament_export_include_directories(include)
ament_package()
