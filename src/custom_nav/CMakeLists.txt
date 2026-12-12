cmake_minimum_required(VERSION 3.16)
project(custom_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---------------------------------------------------------------------------- dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(map_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

find_package(obstacle_detector REQUIRED)


function(custom_nav_link_deps target)
  foreach(dep IN LISTS ARGN)
    if(NOT "${${dep}_TARGETS}" STREQUAL "")
      target_link_libraries(${target} PUBLIC ${${dep}_TARGETS})
    else()
      if(NOT "${${dep}_INCLUDE_DIRS}" STREQUAL "")
        target_include_directories(${target} SYSTEM PUBLIC ${${dep}_INCLUDE_DIRS})
      endif()
      if(NOT "${${dep}_LIBRARIES}" STREQUAL "")
        target_link_libraries(${target} PUBLIC ${${dep}_LIBRARIES})
      endif()
    endif()
  endforeach()
endfunction()

# Adds Gaussian noise and random blips to /scan, publishes /noisy_scan
add_executable(noise_generator src/scan_listener.cpp)
custom_nav_link_deps(noise_generator rclcpp sensor_msgs)

# Picks a reachable (temporary) goal on the global costmap and sends it to Nav2


# Removes rays that hit tracked dynamic obstacles from /noisy_scan, publishes /cleaned_scan
add_executable(obstacle_filter src/obstacle_filter.cpp)
custom_nav_link_deps(obstacle_filter
        rclcpp sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs obstacle_detector)

install(TARGETS noise_generator  obstacle_filter
        DESTINATION lib/${PROJECT_NAME})
        
install(PROGRAMS scripts/sphere_mover.py scripts/run_experiment.py scripts/analyze_run.py
        DESTINATION lib/${PROJECT_NAME})
# -Nav2 plugins
set(plugin_deps
        rclcpp rclcpp_lifecycle pluginlib tf2 tf2_ros tf2_geometry_msgs
        geometry_msgs nav_msgs
        nav2_core nav2_costmap_2d nav2_util)

# Local controller plugin (nav2_core::Controller): Dynamic DWA, also needs the obstacle messages
add_library(custom_nav_controller SHARED src/DynamicDWA.cpp)
target_include_directories(custom_nav_controller PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
custom_nav_link_deps(custom_nav_controller ${plugin_deps} obstacle_detector)

# Global planner plugin (nav2_core::GlobalPlanner)
add_library(custom_nav_planner SHARED src/globalnav.cpp)
target_include_directories(custom_nav_planner PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
custom_nav_link_deps(custom_nav_planner ${plugin_deps})

add_library(custom_nav_costmap SHARED src/DynamicCostmap.cpp)
target_include_directories(custom_nav_costmap PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
custom_nav_link_deps(custom_nav_costmap ${plugin_deps} obstacle_detector)

# pluginlib loads the plugins from install/<pkg>/lib, so both libraries must be installed
install(TARGETS custom_nav_controller custom_nav_planner custom_nav_costmap
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

# Registers both plugins with pluginlib so controller_server / planner_server can load them
pluginlib_export_plugin_description_file(nav2_core custom_nav_plugins.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d custom_nav_costmap_plugins.xml)

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/include)
  install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
endif()

foreach(dir launch config params maps rviz)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${dir})
    install(DIRECTORY ${dir} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

ament_package()