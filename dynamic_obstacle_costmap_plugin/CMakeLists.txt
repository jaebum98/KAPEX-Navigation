cmake_minimum_required(VERSION 3.8)
project(dynamic_obstacle_costmap_plugin)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(dynamic_obstacle_interfaces REQUIRED)

# 실행 파일이 아닌 공유 라이브러리(.so)로 빌드합니다.
add_library(${PROJECT_NAME} SHARED
  src/dynamic_obstacle_layer.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  nav2_costmap_2d
  pluginlib
  dynamic_obstacle_interfaces
)

# 이 매크로는 plugins.xml 파일을 올바른 위치에 설치하고
# pluginlib가 런타임에 플러그인을 찾을 수 있도록 등록합니다.
pluginlib_export_plugin_description_file(nav2_costmap_2d plugins.xml)

install(TARGETS
  ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES
  plugins.xml
  DESTINATION share/${PROJECT_NAME}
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