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
  src/payload_range.cpp
  src/collision_checker.cpp
  src/trajectory_certifier.cpp
  src/controller_interpolation.cpp
  src/time_parameterizer.cpp)
target_include_directories(torque_aware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
# A static archive that something else links into a shared object -- a
# ROS plugin, for instance -- has to be position independent, or the
# link fails with a relocation error against Eigen's cache-size
# statics.
set_target_properties(torque_aware PROPERTIES POSITION_INDEPENDENT_CODE ON)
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
# Installed so that something outside this project can find_package it,
# which is how the ROS wrapper in ros/ gets at it: it depends on this
# library the way it depends on any other CMake package, and this
# library knows nothing about it.
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(TARGETS torque_aware EXPORT torque_awareTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY include/tat DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT torque_awareTargets
  FILE torque_awareTargets.cmake
  NAMESPACE torque_aware::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/torque_aware)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/torque_awareConfig.cmake.in
"@PACKAGE_INIT@
include(CMakeFindDependencyMacro)
find_dependency(pinocchio)
find_dependency(coal)
find_dependency(toppra)
# Not find_dependency(yaml-cpp), which would be enough on its own but
# is not here. find_package(ompl) puts ompl's own cmake directory on
# CMAKE_MODULE_PATH, and that directory contains a Findyaml-cpp.cmake.
# Any consumer that finds OMPL before us -- a MoveIt demo, say -- then
# gets MODULE mode, which asks pkg-config and defines no target at all,
# and the export below fails on a target nobody created. So: insist on
# the config package, and accept the vendored spelling if that is what
# turned up.
if(NOT TARGET yaml-cpp::yaml-cpp)
  find_package(yaml-cpp CONFIG QUIET)
endif()
if(NOT TARGET yaml-cpp::yaml-cpp AND TARGET yaml-cpp)
  set_target_properties(yaml-cpp PROPERTIES IMPORTED_GLOBAL TRUE)
  add_library(yaml-cpp::yaml-cpp ALIAS yaml-cpp)
endif()
if(NOT TARGET yaml-cpp::yaml-cpp)
  message(FATAL_ERROR
    \"torque_aware needs yaml-cpp, and no yaml-cpp::yaml-cpp target \"
    \"could be found or made.\")
endif()
include(\"\${CMAKE_CURRENT_LIST_DIR}/torque_awareTargets.cmake\")
")
configure_package_config_file(
  ${CMAKE_CURRENT_BINARY_DIR}/torque_awareConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/torque_awareConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/torque_aware)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/torque_awareConfigVersion.cmake
  VERSION 0.3.0 COMPATIBILITY SameMinorVersion)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/torque_awareConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/torque_awareConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/torque_aware)
# The model and the limits travel with the library: a ROS node that
# wants the demo arm should not have to be told where this source tree
# was.
install(DIRECTORY config models
  DESTINATION ${CMAKE_INSTALL_DATADIR}/torque_aware)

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
               pipeline collision feasibility torque_recheck
               controller_interpolation limits refusals payload
             first_violation payload_range ur5 arms)
    add_executable(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE
      tat_test_support GTest::gtest GTest::gtest_main)
    target_compile_definitions(test_${name} PRIVATE
      TAT_REPO_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
endif()
