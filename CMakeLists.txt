cmake_minimum_required(VERSION 3.22)
project(torque_aware_trajectory LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Stage 0 only builds the hello-world. The core library (libtorque_aware)
# arrives in stage 2 and must not depend on ROS -- these four packages are
# plain CMake, even though apt installs them under /opt/ros/jazzy.
find_package(pinocchio REQUIRED)
find_package(coal REQUIRED)
find_package(toppra REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(hello_world hello/hello_world.cpp)
target_link_libraries(hello_world PRIVATE
  pinocchio::pinocchio_parsers      # URDF parsing; pulls pinocchio_default
  pinocchio::pinocchio_collision
  coal::coal
  toppra::toppra
  yaml-cpp::yaml-cpp)
# So the program can find the model and the limits without a working
# directory convention. Stage 2 replaces this with a proper data path.
target_compile_definitions(hello_world PRIVATE TAT_REPO_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
