cmake_minimum_required(VERSION 3.18)
project(vegam_moveit LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(vegam CONFIG REQUIRED)

add_library(vegam_moveit SHARED
  src/blending.cpp
  src/cartesian_speed.cpp
  src/group_layout.cpp
  src/joint_limits.cpp
  src/path_validation.cpp
  src/time_parameterization.cpp
  src/timing.cpp
  src/waypoints.cpp)
target_compile_features(vegam_moveit PUBLIC cxx_std_17)
target_include_directories(vegam_moveit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(vegam_moveit
  PUBLIC moveit_core::moveit_planning_interface moveit_core::moveit_planning_scene
         moveit_core::moveit_robot_trajectory moveit_core::moveit_trajectory_processing
  PRIVATE vegam::vegam rclcpp::rclcpp)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(vegam_moveit PRIVATE -Wall -Wextra)
endif()

add_library(vegam_moveit_adapter SHARED src/planning_response_adapter.cpp)
target_link_libraries(vegam_moveit_adapter PRIVATE vegam_moveit pluginlib::pluginlib rclcpp::rclcpp)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(vegam_moveit_adapter PRIVATE -Wall -Wextra)
endif()
pluginlib_export_plugin_description_file(moveit_core vegam_plugins.xml)

install(TARGETS vegam_moveit EXPORT export_vegam_moveit LIBRARY DESTINATION lib)
install(TARGETS vegam_moveit_adapter LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_vegam_moveit HAS_LIBRARY_TARGET)
ament_export_dependencies(moveit_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(moveit_ros_planning REQUIRED)
  ament_add_gtest(test_parameterization test/test_parameterization.cpp)
  target_link_libraries(test_parameterization vegam_moveit moveit_core::moveit_test_utils
    moveit_ros_planning::moveit_planning_pipeline pluginlib::pluginlib)
endif()

ament_package()
