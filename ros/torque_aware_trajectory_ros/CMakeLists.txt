cmake_minimum_required(VERSION 3.22)
project(torque_aware_trajectory_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
# The library this package wraps. It is a plain CMake package and knows
# nothing about ROS; build and install it first, and point
# CMAKE_PREFIX_PATH at where it went. See the README.
find_package(torque_aware REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/LimitViolation.msg
  srv/CertifyTrajectory.srv
  DEPENDENCIES trajectory_msgs builtin_interfaces
)

# What both entry points share: parameters, joint-name mapping, and the
# calls into the library.
add_library(torque_aware_certification src/certification.cpp)
target_include_directories(torque_aware_certification PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(torque_aware_certification PUBLIC
  torque_aware::torque_aware rclcpp::rclcpp)

add_executable(certify_trajectory_node src/certify_trajectory_node.cpp)
target_link_libraries(certify_trajectory_node PRIVATE
  torque_aware_certification)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME}
  rosidl_typesupport_cpp)
target_link_libraries(certify_trajectory_node PRIVATE ${typesupport})
ament_target_dependencies(certify_trajectory_node PUBLIC
  rclcpp trajectory_msgs builtin_interfaces)

add_library(torque_aware_adapters SHARED
  src/time_parameterization_adapter.cpp)
target_link_libraries(torque_aware_adapters PUBLIC
  torque_aware_certification)
ament_target_dependencies(torque_aware_adapters PUBLIC
  rclcpp pluginlib moveit_core moveit_ros_planning)
pluginlib_export_plugin_description_file(moveit_core adapter_plugins.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS torque_aware_certification torque_aware_adapters
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS certify_trajectory_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
# Where the library installed its model and configuration, for the
# launch file's defaults. The library lives in a prefix of its own, so
# this package cannot find it from its own share directory.
get_filename_component(TAT_LIBRARY_SHARE
  "${torque_aware_DIR}/../../../share/torque_aware" ABSOLUTE)
if(NOT EXISTS "${TAT_LIBRARY_SHARE}/models/kuka_iiwa/model.urdf")
  message(FATAL_ERROR "the library's model is not at ${TAT_LIBRARY_SHARE}")
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/torque_aware_share.txt"
  "${TAT_LIBRARY_SHARE}\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/torque_aware_share.txt"
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(name certification adapter)
    ament_add_gtest(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} torque_aware_certification)
    ament_target_dependencies(test_${name}
      rclcpp pluginlib moveit_core moveit_ros_planning)
    target_compile_definitions(test_${name} PRIVATE
      TAT_MODEL_DIR="${torque_aware_DIR}/../../../share/torque_aware"
      TAT_PACKAGE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  endforeach()
  # The service, through the node's own executable.
  ament_add_gtest(test_service test/test_service.cpp TIMEOUT 180)
  target_link_libraries(test_service rclcpp::rclcpp ${typesupport})
  ament_target_dependencies(test_service trajectory_msgs builtin_interfaces)
  target_compile_definitions(test_service PRIVATE
    TAT_SERVICE_NODE="$<TARGET_FILE:certify_trajectory_node>"
    TAT_MODEL_DIR="${torque_aware_DIR}/../../../share/torque_aware"
    TAT_PACKAGE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  add_dependencies(test_service certify_trajectory_node)
  # The launch file's rules, by launching it. Required, not looked for:
  # ci/test.sh fails when it did not run.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_launch test/test_launch.py TIMEOUT 240)
endif()

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp pluginlib moveit_core moveit_ros_planning
  rosidl_default_runtime torque_aware)
ament_package()
