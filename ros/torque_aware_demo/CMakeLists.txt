cmake_minimum_required(VERSION 3.22)
project(torque_aware_demo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ompl REQUIRED)
# yaml-cpp comes in through torque_aware, and only through it: ROS ships
# a vendored yaml-cpp whose config exports a differently named target,
# and finding that one first leaves the library's link interface
# pointing at a target nobody defined.
find_package(torque_aware REQUIRED)
find_package(torque_aware_trajectory_ros REQUIRED)

# Where the library put its models and its limits files.
get_filename_component(TORQUE_AWARE_SHARE
                       "${torque_aware_DIR}/../../../share/torque_aware" ABSOLUTE)

include(cmake/generate_demo_inputs.cmake)

add_library(torque_aware_demo_scene src/demo_scene.cpp)
target_include_directories(torque_aware_demo_scene PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(torque_aware_demo_scene PUBLIC
  torque_aware::torque_aware)
ament_target_dependencies(torque_aware_demo_scene PUBLIC
  rclcpp moveit_core moveit_ros_planning)

add_executable(compare_time_parameterization
  src/compare_time_parameterization.cpp)
target_link_libraries(compare_time_parameterization PRIVATE
  torque_aware_demo_scene
  torque_aware_trajectory_ros::torque_aware_certification
  ${OMPL_LIBRARIES})
target_include_directories(compare_time_parameterization PRIVATE
  ${OMPL_INCLUDE_DIRS})
ament_target_dependencies(compare_time_parameterization PUBLIC
  rclcpp moveit_core moveit_ros_planning pluginlib)

# The pre-registered comparison against TOTG with derated acceleration;
# see docs/derating_preregistration.md.
add_executable(derating_experiment src/derating_experiment.cpp)
target_link_libraries(derating_experiment PRIVATE
  torque_aware_demo_scene
  torque_aware_trajectory_ros::torque_aware_certification
  ${OMPL_LIBRARIES})
target_include_directories(derating_experiment PRIVATE ${OMPL_INCLUDE_DIRS})
ament_target_dependencies(derating_experiment PUBLIC
  rclcpp moveit_core moveit_ros_planning pluginlib)

# The acceleration-by-payload grid, the dense torque check and the
# timing; see docs/grid_preregistration.md. The dense check calls
# joint_trajectory_controller's own interpolation, so this is built only
# where that package is installed. CI installs it and sets
# TAT_REQUIRE_CONTROLLER, so there a missing controller is an error and
# not a skipped test.
option(TAT_REQUIRE_CONTROLLER
       "fail if joint_trajectory_controller is not installed" OFF)
if(TAT_REQUIRE_CONTROLLER)
  find_package(joint_trajectory_controller REQUIRED)
else()
  find_package(joint_trajectory_controller QUIET)
endif()
if(joint_trajectory_controller_FOUND)
  add_executable(followup_experiments src/followup_experiments.cpp)
  target_link_libraries(followup_experiments PRIVATE
    torque_aware_demo_scene
    torque_aware_trajectory_ros::torque_aware_certification
    ${OMPL_LIBRARIES})
  target_include_directories(followup_experiments PRIVATE ${OMPL_INCLUDE_DIRS})
  ament_target_dependencies(followup_experiments PUBLIC
    rclcpp moveit_core moveit_ros_planning pluginlib
    joint_trajectory_controller)
  # Which output variant keeps the controller's interpolation inside
  # the torque limits; see docs/followup_results.md.
  add_executable(interpolation_diagnosis src/interpolation_diagnosis.cpp)
  target_link_libraries(interpolation_diagnosis PRIVATE
    torque_aware_demo_scene
    torque_aware_trajectory_ros::torque_aware_certification
    ${OMPL_LIBRARIES})
  target_include_directories(interpolation_diagnosis PRIVATE ${OMPL_INCLUDE_DIRS})
  ament_target_dependencies(interpolation_diagnosis PUBLIC
    rclcpp moveit_core moveit_ros_planning pluginlib
    joint_trajectory_controller)
  # How the plugin's controller recheck should probe; see
  # docs/followup_results.md.
  add_executable(probing_comparison src/probing_comparison.cpp)
  target_link_libraries(probing_comparison PRIVATE
    torque_aware_demo_scene
    torque_aware_trajectory_ros::torque_aware_certification
    ${OMPL_LIBRARIES})
  target_include_directories(probing_comparison PRIVATE ${OMPL_INCLUDE_DIRS})
  ament_target_dependencies(probing_comparison PUBLIC
    rclcpp moveit_core moveit_ros_planning joint_trajectory_controller)
  # The derating comparison again, judged on the controller's
  # interpolation; see docs/derating_controller_preregistration.md.
  add_executable(derating_controller src/derating_controller.cpp)
  target_link_libraries(derating_controller PRIVATE
    torque_aware_demo_scene
    torque_aware_trajectory_ros::torque_aware_certification
    ${OMPL_LIBRARIES})
  target_include_directories(derating_controller PRIVATE ${OMPL_INCLUDE_DIRS})
  ament_target_dependencies(derating_controller PUBLIC
    rclcpp moveit_core moveit_ros_planning pluginlib joint_trajectory_controller)
  install(TARGETS followup_experiments interpolation_diagnosis probing_comparison
          derating_controller
          DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "joint_trajectory_controller not found: "
                 "followup_experiments, interpolation_diagnosis, probing_comparison and "
                 "derating_controller are not built")
endif()

# Where the plugin's fixed overhead over TOTG comes from; see
# docs/followup_results.md, section 6.
add_executable(overhead_decomposition src/overhead_decomposition.cpp)
target_link_libraries(overhead_decomposition PRIVATE
  torque_aware_demo_scene
  torque_aware_trajectory_ros::torque_aware_certification
  ${OMPL_LIBRARIES})
target_include_directories(overhead_decomposition PRIVATE ${OMPL_INCLUDE_DIRS})
ament_target_dependencies(overhead_decomposition PUBLIC
  rclcpp moveit_core moveit_ros_planning pluginlib)

add_executable(run_demo src/run_demo.cpp)
target_link_libraries(run_demo PRIVATE torque_aware_demo_scene)
ament_target_dependencies(run_demo PUBLIC
  rclcpp moveit_core moveit_ros_planning moveit_ros_planning_interface)

install(TARGETS torque_aware_demo_scene
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS compare_time_parameterization derating_experiment
                overhead_decomposition run_demo
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch rviz scripts DESTINATION share/${PROJECT_NAME})
install(DIRECTORY "${TAT_GENERATED}/config" "${TAT_GENERATED}/models"
        DESTINATION share/${PROJECT_NAME})
# The library's own limits and inertia files, so the demo is one
# package to point a launch file at.
install(FILES
  "${TORQUE_AWARE_SHARE}/config/kuka_iiwa_limits.yaml"
  "${TORQUE_AWARE_SHARE}/config/kuka_iiwa_pybullet_inertia.yaml"
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_demo_inputs test/test_demo_inputs.cpp)
  target_link_libraries(test_demo_inputs torque_aware_demo_scene)
  ament_target_dependencies(test_demo_inputs
    rclcpp moveit_core moveit_ros_planning)
  target_compile_definitions(test_demo_inputs PRIVATE
    TAT_DEMO_GENERATED="${TAT_GENERATED}"
    TAT_DEMO_SOURCE="${CMAKE_CURRENT_SOURCE_DIR}")
  # The library's copy of the controller's interpolation, against the
  # controller's own code -- only where that code is installed.
  if(joint_trajectory_controller_FOUND)
    ament_add_gtest(test_controller_quintic test/test_controller_quintic.cpp)
    target_link_libraries(test_controller_quintic
      torque_aware_trajectory_ros::torque_aware_certification)
    ament_target_dependencies(test_controller_quintic
      rclcpp joint_trajectory_controller)
  endif()
endif()

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp moveit_core moveit_ros_planning
  torque_aware_trajectory_ros)
ament_package()
