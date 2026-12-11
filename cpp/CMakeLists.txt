cmake_minimum_required(VERSION 3.16)
project(parallax_car CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(ai_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
# nlohmann/json: the system's, or a copy in third_party/ (deploy_cpp.sh brings one if the board has none)
find_path(NLOHMANN_DIR nlohmann/json.hpp HINTS ${CMAKE_CURRENT_SOURCE_DIR}/third_party REQUIRED)

# The BPU library exists on the board only. DNN_INCLUDE_DIR (a folder holding dnn/hb_dnn.h) compile-checks it elsewhere.
find_library(DNN_LIBRARY dnn HINTS /usr/lib /usr/hobot/lib)
find_path(DNN_INCLUDE_DIR dnn/hb_dnn.h HINTS /usr/include)

# the matcher shared with the Python nodes (REALPATH: the package may be symlinked into a workspace)
get_filename_component(PACKAGE_DIR ${CMAKE_CURRENT_SOURCE_DIR} REALPATH)
set(MATCHER ${PACKAGE_DIR}/../src/native/box_disparity.cpp)

# ---- the car's logic, no ROS
add_library(parallax_core STATIC
  src/core/driver.cpp
  src/core/guidance.cpp
  src/core/junction.cpp
  src/core/junction_vision.cpp
  src/core/lane_change.cpp
  src/core/lane_geom.cpp
  src/core/lidar_geom.cpp
  src/core/odometry.cpp
  src/core/perception.cpp
  src/core/planner.cpp
  src/core/replan.cpp
  src/core/road_users.cpp
  src/core/route_map.cpp
  src/core/safety_gate.cpp
  src/core/signal_map.cpp
  src/core/signal_timing.cpp
  src/core/stereo_geom.cpp
  ${MATCHER})
target_include_directories(parallax_core PUBLIC include ${OpenCV_INCLUDE_DIRS} ${NLOHMANN_DIR})
target_link_libraries(parallax_core PUBLIC ${OpenCV_LIBS})
if(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
  # the Cortex-A55's dot-product instructions in the stereo matcher
  set_source_files_properties(${MATCHER} PROPERTIES COMPILE_OPTIONS "-O3;-mcpu=native")
endif()

add_library(parallax_bpu STATIC src/core/bpu_detector.cpp)
target_include_directories(parallax_bpu PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(parallax_bpu PUBLIC parallax_core)
if(DNN_LIBRARY AND DNN_INCLUDE_DIR)
  message(STATUS "BPU detector: on (${DNN_LIBRARY})")
  target_compile_definitions(parallax_bpu PRIVATE PARALLAX_WITH_BPU)
  target_include_directories(parallax_bpu PRIVATE ${DNN_INCLUDE_DIR})
  # libdnn needs other system libraries that only the board has
  target_link_libraries(parallax_bpu PUBLIC ${DNN_LIBRARY} -Wl,--allow-shlib-undefined)
else()
  message(STATUS "BPU detector: off (no libdnn): the perception node will not start on this machine")
endif()

# ---- composable nodes, each also as its own program
# a macro, not a function: rclcpp_components_register_node collects the plugins in a variable that ament_package() reads
macro(parallax_node name class)
  add_library(${name}_component SHARED src/nodes/${name}_node.cpp)
  ament_target_dependencies(${name}_component rclcpp rclcpp_components ackermann_msgs ai_msgs nav_msgs sensor_msgs
                            std_msgs)
  target_link_libraries(${name}_component ${ARGN})
  rclcpp_components_register_node(${name}_component PLUGIN "parallax::${class}" EXECUTABLE ${name}_node)
  install(TARGETS ${name}_component LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
endmacro()

parallax_node(planner PlannerNode parallax_core)
parallax_node(safety SafetyNode parallax_core)
parallax_node(odometry OdometryNode parallax_core)
parallax_node(hil_input HilInputNode parallax_core)
parallax_node(stereo_yolo StereoYoloNode parallax_bpu parallax_core)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
