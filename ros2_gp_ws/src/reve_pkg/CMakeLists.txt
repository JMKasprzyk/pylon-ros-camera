cmake_minimum_required(VERSION 3.8)
project(reve_pkg)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_msgs REQUIRED)
find_package(ars548_messages REQUIRED)
find_package(Eigen3 REQUIRED)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)
add_definitions(${PCL_DEFINITIONS})

# lib for reve_core
add_library(reve_core
  reve_core/radar_point_cloud.cpp
  reve_core/ego_velocity_estimator.cpp
)
ament_target_dependencies(reve_core
    rclcpp std_msgs sensor_msgs ars548_messages pcl_conversions
)

target_link_libraries(reve_core ${PCL_LIBRARIES})
# target_compile_definitions(reve_core PUBLIC PCL_NO_PRECOMPILE)

# --- Component lib (REVE node) ---
add_library(reve_cloud_component SHARED
  src/ego_velocity_estimator_node.cpp
)

target_include_directories(reve_cloud_component PUBLIC include)

target_link_libraries(reve_cloud_component
  reve_core
  ${PCL_LIBRARIES}
)

ament_target_dependencies(reve_cloud_component
  rclcpp
  rclcpp_components
  std_msgs 
  sensor_msgs
  geometry_msgs
  ars548_messages 
  pcl_conversions
)

# target_compile_definitions(reve_cloud_component PUBLIC PCL_NO_PRECOMPILE)

# register components
rclcpp_components_register_nodes(reve_cloud_component "reve_pkg::EgoVelocityEstimatorNode")

install(TARGETS
  reve_core
  reve_cloud_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch/  DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/  DESTINATION share/${PROJECT_NAME}/config)

ament_export_include_directories(include)
ament_export_dependencies(rclcpp rclcpp_components sensor_msgs std_msgs ars548_messages pcl_conversions)

ament_package()
