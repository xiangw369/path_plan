cmake_minimum_required(VERSION 3.8)
project(grid_path_searcher)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree search io)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

# Directory-scope PCL setup (kept CMake-3.8 compatible; target_link_directories
# would require CMake >= 3.13).
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(demo_node
  src/demo_node.cpp
  src/Astar_searcher.cpp
  src/read_only/JPS_utils.cpp
  src/read_only/JPS_searcher.cpp
)

target_link_libraries(demo_node
  ${PCL_LIBRARIES}
)

ament_target_dependencies(demo_node
  rclcpp
  std_msgs
  nav_msgs
  visualization_msgs
  sensor_msgs
  geometry_msgs
  pcl_conversions
)

add_executable(random_complex
  src/random_complex_generator.cpp
)

target_link_libraries(random_complex
  ${PCL_LIBRARIES}
)

ament_target_dependencies(random_complex
  rclcpp
  std_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  pcl_conversions
)

install(TARGETS
  demo_node
  random_complex
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# Keep the exported include dir in sync with the install destination above,
# otherwise downstream packages would be pointed at a non-existent path.
ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_dependencies(rclcpp Eigen3 PCL)

ament_package()
