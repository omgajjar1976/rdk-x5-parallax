cmake_minimum_required(VERSION 3.16)
project(parallax_dashboard CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(Qt6 REQUIRED COMPONENTS Widgets)
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio)
find_package(rclcpp REQUIRED)
find_package(ai_msgs REQUIRED)        # from sim/standin/ros_ws
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)

add_executable(parallax_dashboard dashboard.cpp)
target_link_libraries(parallax_dashboard Qt6::Widgets ${OpenCV_LIBS})
target_compile_definitions(parallax_dashboard PRIVATE SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
ament_target_dependencies(parallax_dashboard rclcpp ai_msgs sensor_msgs std_msgs rosgraph_msgs ackermann_msgs)

add_executable(dash_parity parity.cpp)
target_link_libraries(dash_parity Qt6::Core ${OpenCV_LIBS})
