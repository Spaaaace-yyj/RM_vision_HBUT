cmake_minimum_required(VERSION 3.8)
project(gimbal_handeye_calibration)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(apriltag REQUIRED)
find_package(auto_aim_interfaces REQUIRED)

# Solver and session I/O are independent of ROS so they can be reused by the
# offline tool and by unit tests.
add_library(handeye_core
  src/handeye_solver.cpp
  src/session_io.cpp
  src/apriltag_detector.cpp
)
target_include_directories(handeye_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(handeye_core
  PUBLIC
    ${OpenCV_LIBS}
    Eigen3::Eigen
    yaml-cpp
    apriltag::apriltag
)

add_executable(handeye_calibrator_node
  src/calibrator_node.cpp
  src/calibrator_main.cpp
)
target_link_libraries(handeye_calibrator_node handeye_core)
ament_target_dependencies(handeye_calibrator_node
  rclcpp
  sensor_msgs
  cv_bridge
  auto_aim_interfaces
)

add_executable(handeye_offline src/offline_main.cpp)
target_link_libraries(handeye_offline handeye_core)

install(TARGETS
  handeye_calibrator_node
  handeye_offline
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_handeye_solver test/test_handeye_solver.cpp)
  if(TARGET test_handeye_solver)
    target_link_libraries(test_handeye_solver handeye_core)
  endif()
  ament_add_gtest(test_session_io test/test_session_io.cpp)
  if(TARGET test_session_io)
    target_link_libraries(test_session_io handeye_core)
  endif()
endif()

ament_package()
