cmake_minimum_required(VERSION 3.8)
project(rviz_plugins)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# NOTE: the ROS 1 build only compiled pose_tool / goal_tool. The map displays are
# converted to the ROS 2 API but stay disabled, matching the original
# CMakeLists.txt where their sources were commented out.
option(BUILD_MAP_DISPLAYS "Build ProbMapDisplay / AerialMapDisplay" OFF)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(rviz_default_plugins REQUIRED)

find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets)
set(QT_LIBRARIES Qt5::Widgets)

## NOTE (ROS 2): the ROS 1 file defined -DQT_NO_KEYWORDS here. That define must
## NOT be used in ROS 2: rviz_rendering/render_window.hpp is part of the public
## rviz2 API and uses the bare `public slots:` keyword, so a project-wide
## QT_NO_KEYWORDS makes it fail with "expected ':' before 'slots'".
## Our own sources exclusively use the macro forms (Q_SLOTS / Q_SIGNALS / Q_EMIT),
## so dropping the define is safe here.

## Here we specify which header files need to be run through "moc",
## Qt's meta-object compiler.
set(MOC_FILES
  src/goal_tool.h
)

set(SOURCE_FILES
  src/pose_tool.cpp
  src/goal_tool.cpp
  ${MOC_FILES}
)

if(BUILD_MAP_DISPLAYS)
  qt5_wrap_cpp(MAP_MOC_FILES
    src/probmap_display.h
    src/aerialmap_display.h
  )
  list(APPEND SOURCE_FILES
    src/probmap_display.cpp
    src/aerialmap_display.cpp
    ${MAP_MOC_FILES}
  )
endif()

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES})

target_include_directories(${PROJECT_NAME} PRIVATE
  src
)

ament_target_dependencies(${PROJECT_NAME}
  pluginlib
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_geometry_msgs
  rviz_common
  rviz_rendering
  rviz_default_plugins
)

target_link_libraries(${PROJECT_NAME} ${QT_LIBRARIES})

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/media/)
  install(DIRECTORY media/
    DESTINATION share/${PROJECT_NAME}/media)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/icons/)
  install(DIRECTORY icons/
    DESTINATION share/${PROJECT_NAME}/icons)
endif()

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

ament_package()
