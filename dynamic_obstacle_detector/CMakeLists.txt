cmake_minimum_required(VERSION 3.8)
project(dynamic_obstacle_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(dynamic_obstacle_interfaces REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(detector_node src/detector_node.cpp)

target_include_directories(detector_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(detector_node
  rclcpp
  nav_msgs
  nav2_msgs
  cv_bridge
  sensor_msgs
  dynamic_obstacle_interfaces
)

# OpenCV 라이브러리를 실행 파일에 링크합니다.
target_link_libraries(detector_node ${OpenCV_LIBRARIES})

install(TARGETS
  detector_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()