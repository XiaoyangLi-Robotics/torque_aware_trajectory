cmake_minimum_required(VERSION 3.22)
project(torque_aware_trajectory LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The core library must not depend on ROS. These four are plain CMake
# packages even though apt installs them under /opt/ros/jazzy.
find_package(pinocchio REQUIRED)
find_package(coal REQUIRED)
find_package(toppra REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(torque_aware
  src/spline.cpp
  src/robot_model.cpp
  src/time_rescaler.cpp
  src/path.cpp
  src/parametrizer.cpp
  src/torque_checker.cpp
  src/collision_checker.cpp
  src/trajectory_certifier.cpp
  src/time_parameterizer.cpp)
target_include_directories(torque_aware PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
# Keep the compiler from contracting a multiply and an add into one
# fused instruction. GCC does that by default, and the fused form is
# *more* accurate -- which is the problem: this library's job is to
# reproduce what a Python prototype computed, and the prototype's
# arithmetic was not fused. One such difference was measured, not
# imagined: a path segment whose length divides exactly into the
# resampling spacing came out one ulp long, which inserted an extra
# waypoint, which moved every spline knot after it. Three of the
# prototype's 180 trials resampled differently until this flag went in.
target_compile_options(torque_aware PUBLIC
  $<$<OR:$<CXX_COMPILER_ID:GNU>,$<CXX_COMPILER_ID:Clang>>:-ffp-contract=off>)

target_link_libraries(torque_aware PUBLIC
  pinocchio::pinocchio_parsers      # URDF parsing; pulls pinocchio_default
  pinocchio::pinocchio_collision
  coal::coal
  toppra::toppra
  yaml-cpp::yaml-cpp)

add_executable(hello_world hello/hello_world.cpp)
target_link_libraries(hello_world PRIVATE torque_aware)
# So the program can find the model and the limits without depending on
# the working directory.
target_compile_definitions(hello_world PRIVATE TAT_REPO_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

# ---------------------------------------------------------------------
# Tests. The golden data they are graded against is in test/golden,
# exported from the PyBullet prototype -- see test/golden/README.md.
# ---------------------------------------------------------------------
option(TAT_BUILD_TESTS "Build the golden tests" ON)
if(TAT_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  find_package(Boost REQUIRED COMPONENTS json)

  add_library(tat_test_support test/golden.cpp)
  target_include_directories(tat_test_support PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(tat_test_support PUBLIC
    torque_aware Boost::json GTest::gtest)
  target_compile_definitions(tat_test_support PUBLIC
    TAT_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/golden")

  add_executable(time_parameterization benchmark/time_parameterization.cpp)
  target_link_libraries(time_parameterization PRIVATE tat_test_support)
  target_compile_definitions(time_parameterization PRIVATE
    TAT_REPO_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

  foreach(name spline inverse_dynamics time_rescaler parameterization_strict
               pipeline collision feasibility)
    add_executable(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE
      tat_test_support GTest::gtest GTest::gtest_main)
    target_compile_definitions(test_${name} PRIVATE
      TAT_REPO_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
endif()
