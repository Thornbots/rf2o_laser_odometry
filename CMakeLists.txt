cmake_minimum_required(VERSION 3.5)
project(rf2o_laser_odometry)


if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2  REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

## System dependencies are found with CMake's conventions
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)


set(EXECUTABLE_NAME "rf2o_laser_odometry_node")

## Specify additional locations of header files
## Your package locations should be listed before other locations
add_executable(${EXECUTABLE_NAME} 
    src/CLaserOdometry2DNode.cpp
    src/CLaserOdometry2D.cpp)

include_directories(
  include include/
)


set(DEPENDENCIES
  "rclcpp"           
  "std_msgs"         
  "geometry_msgs" 
  "tf2_geometry_msgs"
  "tf2"
  "tf2_ros"
  "sensor_msgs"
  "nav_msgs"
  "diagnostic_msgs"
  "eigen3_cmake_module"
)

##target_include_directories(${PROJECT_NAME} PUBLIC ${Eigen3_INCLUDE_DIRS})
ament_target_dependencies(${EXECUTABLE_NAME} ${DEPENDENCIES})

## Declare a cpp library
add_library(${PROJECT_NAME} src/CLaserOdometry2D.cpp)

## Declare a cpp executable
ament_target_dependencies(${PROJECT_NAME} ${DEPENDENCIES})

install(TARGETS ${EXECUTABLE_NAME}
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY launch  
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_match_quality test/test_match_quality.cpp)
  target_link_libraries(test_match_quality ${PROJECT_NAME})
  # Keep DDS/TF node churn bounded per process, including under colcon/CTest.
  add_library(rf2o_node_test STATIC src/CLaserOdometry2DNode.cpp)
  target_compile_definitions(rf2o_node_test PRIVATE RF2O_NODE_TEST)
  ament_target_dependencies(rf2o_node_test ${DEPENDENCIES})
  target_link_libraries(rf2o_node_test ${PROJECT_NAME})
  foreach(test_name test_startup test_reference_motion test_reference_lifecycle test_clock_reset
      test_odom_reset test_fast_match)
    ament_add_gtest(${test_name} test/${test_name}.cpp TIMEOUT 120)
    target_compile_definitions(${test_name} PRIVATE RF2O_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test")
    target_link_libraries(${test_name} rf2o_node_test)
  endforeach()
endif()

ament_package()

