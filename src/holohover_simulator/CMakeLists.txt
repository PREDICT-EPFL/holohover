cmake_minimum_required(VERSION 3.8)
project(holohover_simulator)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(yaml-cpp REQUIRED)

find_package(tf2_ros REQUIRED)
find_package(geometry_msgs)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(holohover_msgs REQUIRED)
find_package(holohover_common REQUIRED)
find_package(box2d REQUIRED)


#set build type to RELEASE by default
if (NOT EXISTS ${CMAKE_BINARY_DIR}/CMakeCache.txt)
  if (NOT CMAKE_BUILD_TYPE OR CMAKE_BUILD_TYPE STREQUAL "")
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)
  endif()
endif()

#set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)

message(STATUS "Building ${CMAKE_BUILD_TYPE}")

add_executable(simulator src/simulator_node.cpp)
# TODO: [Lyrical] ament_target_dependencies() was removed in Lyrical, replaced by target_link_libraries()
# with the dependencies' CMake targets (pkg::pkg, ${msg_pkg_TARGETS})
target_link_libraries(simulator rclcpp::rclcpp ${holohover_msgs_TARGETS} holohover_common::holohover_common ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} tf2_ros::tf2_ros ${visualization_msgs_TARGETS})
target_link_libraries(simulator box2d yaml-cpp)

# offline replay of the puck physics (scripts/impact_comparison.py)
add_executable(collision_replay src/collision_replay.cpp)
target_link_libraries(collision_replay rclcpp::rclcpp ${std_msgs_TARGETS})
target_link_libraries(collision_replay box2d yaml-cpp)

install(DIRECTORY
  config gui
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/impact_comparison.py
  scripts/hit_comparison.py
  scripts/wall_comparison.py
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  simulator collision_replay
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
