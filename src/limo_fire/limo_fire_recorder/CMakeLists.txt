cmake_minimum_required(VERSION 3.8)
project(limo_fire_recorder)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosbag2_transport REQUIRED)
find_package(keyboard_handler REQUIRED)
find_package(limo_fire_msgs REQUIRED)

# 뷰어 단추로 녹화 시작·멈춤 (~/record 서비스, ~/status 상태). 녹화는 ros2 bag record 와 같은 rosbag2_transport::Recorder 를 이 프로세스 안에서
add_executable(recorder src/recorder_node.cpp)
target_include_directories(recorder PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(recorder rclcpp rosbag2_cpp rosbag2_storage rosbag2_transport keyboard_handler limo_fire_msgs)

install(TARGETS recorder DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_recorder_logic test/test_recorder_logic.cpp)
  target_include_directories(test_recorder_logic PRIVATE include)
endif()

ament_package()
