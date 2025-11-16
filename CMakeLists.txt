cmake_minimum_required(VERSION 3.8)
project(laserline)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)


find_package(PkgConfig REQUIRED)
pkg_check_modules(ncurses REQUIRED ncurses)

# Include directories
include_directories(
  include
)

# Declare the executable
add_executable(laserline 
  src/main.cpp 
  src/laser_feature_ros.cpp 
  src/line_feature.cpp
)

# Specify libraries to link executable
target_link_libraries(laserline
  ${ncurses_LIBRARIES}
)

# Add dependencies
ament_target_dependencies(laserline
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
)

# Install the executable
install(TARGETS
  laserline
  DESTINATION lib/${PROJECT_NAME}
)

# Install include directories
install(
  DIRECTORY include/
  DESTINATION include
)

# Install launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
