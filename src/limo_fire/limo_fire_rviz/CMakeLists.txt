cmake_minimum_required(VERSION 3.8)
project(limo_fire_rviz)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rviz_2d_overlay_msgs REQUIRED)
find_package(limo_fire_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
set(CMAKE_AUTOMOC ON)

# 탐사 패널: 버튼 → <노드>/enable · 연기 모드 패널: 버튼 → /smoke_mode/set · 순찰 패널: 버튼 → /mission/set_patrol (README)
add_library(${PROJECT_NAME} SHARED
  src/explore_panel.cpp include/${PROJECT_NAME}/explore_panel.hpp
  src/smoke_panel.cpp include/${PROJECT_NAME}/smoke_panel.hpp
  src/patrol_panel.cpp include/${PROJECT_NAME}/patrol_panel.hpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
ament_target_dependencies(${PROJECT_NAME} rclcpp rviz_common pluginlib std_msgs std_srvs geometry_msgs nav_msgs limo_fire_msgs)
pluginlib_export_plugin_description_file(rviz_common plugins.xml)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

# 초음파 거리 글: /ultrasonic/* → 화면 오른쪽 위 OverlayText (viewer.launch.xml 이 띄움, config/sonar_overlay.yaml)
add_executable(sonar_overlay src/sonar_overlay_node.cpp)
target_include_directories(sonar_overlay PRIVATE include)
ament_target_dependencies(sonar_overlay rclcpp sensor_msgs rviz_2d_overlay_msgs)
install(TARGETS sonar_overlay DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sonar_text test/test_sonar_text.cpp)
  target_include_directories(test_sonar_text PRIVATE include)
endif()

ament_export_libraries(${PROJECT_NAME})
ament_package()
