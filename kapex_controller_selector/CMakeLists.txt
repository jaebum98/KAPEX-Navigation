cmake_minimum_required(VERSION 3.8)
project(kapex_controller_selector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(controller_selector_node src/controller_selector_node.cpp)
target_compile_features(controller_selector_node PUBLIC cxx_std_17)
ament_target_dependencies(controller_selector_node
  nav2_msgs
  rclcpp
  std_msgs
)

install(TARGETS controller_selector_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
