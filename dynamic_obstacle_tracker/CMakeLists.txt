cmake_minimum_required(VERSION 3.8)
project(dynamic_obstacle_tracker)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(dynamic_obstacle_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(dlib REQUIRED)

add_executable(tracker_node src/tracker_node.cpp)

# 패키지 자체의 헤더와 Eigen3 헤더를 포함 경로에 추가합니다.
target_include_directories(tracker_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

# ROS 의존성을 ament 매크로를 통해 관리합니다.
ament_target_dependencies(tracker_node
  rclcpp
  geometry_msgs
  dynamic_obstacle_interfaces
)

# dlib 라이브러리를 링크합니다. (PRIVATE 키워드 제거)
target_link_libraries(tracker_node dlib::dlib)

install(TARGETS
  tracker_node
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