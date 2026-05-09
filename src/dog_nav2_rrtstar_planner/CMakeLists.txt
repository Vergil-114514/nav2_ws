cmake_minimum_required(VERSION 3.8)
project(dog_nav2_rrtstar_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/rrtstar_planner.cpp
  src/costmap_utils.cpp
  src/rrtstar_core.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2_ros
)

pluginlib_export_plugin_description_file(nav2_core global_planner_plugin.xml)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES global_planner_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_plugin_load test/test_plugin_load.cpp)
  if(TARGET test_plugin_load)
    ament_target_dependencies(test_plugin_load
      nav2_core
      pluginlib
    )
  endif()

  ament_add_gtest(test_costmap_utils test/test_costmap_utils.cpp)
  if(TARGET test_costmap_utils)
    target_link_libraries(test_costmap_utils ${PROJECT_NAME})
    ament_target_dependencies(test_costmap_utils
      geometry_msgs
      nav2_costmap_2d
    )
  endif()

  ament_add_gtest(test_rrtstar_core test/test_rrtstar_core.cpp)
  if(TARGET test_rrtstar_core)
    target_link_libraries(test_rrtstar_core ${PROJECT_NAME})
    ament_target_dependencies(test_rrtstar_core
      nav2_costmap_2d
    )
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2_ros
)

ament_package()
