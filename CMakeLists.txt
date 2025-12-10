cmake_minimum_required(VERSION 3.8)
project(drone_path_planner)

# Compiler settings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# =============================================================================
# DEPENDENCIES
# =============================================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# =============================================================================
# CUSTOM MESSAGES AND SERVICES
# =============================================================================
rosidl_generate_interfaces(${PROJECT_NAME}
  # Messages
  "msg/Waypoint.msg"
  "msg/PlannerStatus.msg"
  "msg/Mission.msg"
  "msg/SensorHealth.msg"
  # Services
  "srv/SetMission.srv"
  "srv/EmergencyStop.srv"
  "srv/GetStatus.srv"
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
    std_msgs
)

# =============================================================================
# INCLUDE DIRECTORIES
# =============================================================================
include_directories(
  include
  ${Eigen3_INCLUDE_DIRS}
)

# =============================================================================
# MAIN EXECUTABLE
# =============================================================================
add_executable(path_planner_node
  src/main.cpp
  src/path_planner_node.cpp
  src/lidar_processor.cpp
  src/health_monitor.cpp
  src/collision_avoidance.cpp
)

ament_target_dependencies(path_planner_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  px4_msgs
)

target_link_libraries(path_planner_node
  Eigen3::Eigen
)

# Link custom messages to executable
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(path_planner_node "${cpp_typesupport_target}")

# =============================================================================
# INSTALL
# =============================================================================
install(TARGETS
  path_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()

