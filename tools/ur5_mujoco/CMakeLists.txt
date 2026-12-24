# Built by compare.py against the installed library. Not part of the
# library's own build, and not run by CI.
cmake_minimum_required(VERSION 3.22)
project(ur5_library_torques LANGUAGES CXX)
find_package(torque_aware REQUIRED)
add_executable(library_torques library_torques.cpp)
target_link_libraries(library_torques PRIVATE torque_aware::torque_aware)
