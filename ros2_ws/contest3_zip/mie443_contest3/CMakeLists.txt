cmake_minimum_required(VERSION 3.8)
project(mie443_contest3)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 11)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(BUILD_DEPTH_FOLLOWER "Build C++ depth-based follower (requires cv_bridge)" OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge QUIET)
find_package(OpenCV REQUIRED)
find_package(irobot_create_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclpy REQUIRED)
find_package(depthai_ros_msgs REQUIRED)
find_package(turtlebot4_msgs REQUIRED)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
)

if(BUILD_DEPTH_FOLLOWER)
  if(NOT cv_bridge_FOUND)
    message(FATAL_ERROR "BUILD_DEPTH_FOLLOWER is ON but cv_bridge was not found. Install ros-jazzy-cv-bridge or set BUILD_DEPTH_FOLLOWER=OFF.")
  endif()

  add_executable(person_follower_node src/person_follower_node.cpp)
  ament_target_dependencies(person_follower_node
    rclcpp
    sensor_msgs
    geometry_msgs
    visualization_msgs
    image_transport
    cv_bridge
    irobot_create_msgs
    std_srvs
  )
  target_link_libraries(person_follower_node ${OpenCV_LIBRARIES})
endif()

add_executable(contest3_node src/contest3_node.cpp)
ament_target_dependencies(contest3_node
  rclcpp
  geometry_msgs
  irobot_create_msgs
  std_srvs
)

install(TARGETS
  contest3_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_DEPTH_FOLLOWER)
  install(TARGETS
    person_follower_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(PROGRAMS
  scripts/followbot.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
