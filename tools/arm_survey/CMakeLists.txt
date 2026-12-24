# Built by hand against the installed library; see docs/arm_survey.md. Not
# part of the library's own build, and not run by CI.
cmake_minimum_required(VERSION 3.22)
project(arm_survey LANGUAGES CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(torque_aware REQUIRED)
add_executable(survey survey.cpp)
target_link_libraries(survey PRIVATE torque_aware::torque_aware)
# compare_mujoco.py's side of the library, shared with the UR5 comparison.
add_executable(library_torques ../ur5_mujoco/library_torques.cpp)
target_link_libraries(library_torques PRIVATE torque_aware::torque_aware)
