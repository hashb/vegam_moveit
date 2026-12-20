cmake_minimum_required(VERSION 3.18)
project(vegam_moveit_comparison LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(ompl REQUIRED)
find_package(rclcpp REQUIRED)
find_package(vegam_moveit REQUIRED)

add_executable(compare_parameterizers src/compare_parameterizers.cpp)
target_compile_features(compare_parameterizers PRIVATE cxx_std_17)
target_link_libraries(compare_parameterizers PRIVATE
  Eigen3::Eigen
  geometric_shapes::geometric_shapes
  moveit_core::moveit_kinematic_constraints
  moveit_core::moveit_planning_scene
  moveit_core::moveit_robot_model
  moveit_core::moveit_robot_state
  moveit_core::moveit_robot_trajectory
  moveit_core::moveit_trajectory_processing
  moveit_ros_planning::moveit_planning_pipeline
  moveit_ros_planning::moveit_robot_model_loader
  ompl::ompl
  rclcpp::rclcpp
  vegam_moveit::vegam_moveit)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(compare_parameterizers PRIVATE -Wall -Wextra)
endif()

install(TARGETS compare_parameterizers DESTINATION lib/${PROJECT_NAME})

ament_package()
