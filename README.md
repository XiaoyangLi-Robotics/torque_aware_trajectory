# torque_aware_trajectory

Torque and payload certification for a 7-axis arm, in C++17, with a thin
ROS 2 / MoveIt 2 layer on top.

The question it answers: **can this arm actually execute this trajectory,
given what its joints can produce and what it is carrying?** A path that is
collision-free and kinematically valid can still demand more torque than an
axis can deliver, and more so under payload. This library times the
trajectory so that it cannot.

It began as a PyBullet prototype in a graduate course project; this
repository is the port of its certification half to C++, so it can run
inside a standard planning pipeline instead of beside one.

Status: **stage 0** -- environment stood up, hello-world builds and runs.
Nothing below it is implemented yet.

## Layout

```
config/     published per-axis limits, with their sources
hello/      stage 0 acceptance program
models/     the arm model, vendored so results do not depend on a pip package
```

## Building

Needs ROS 2 Jazzy's binary packages for the maths libraries (they are plain
CMake packages; the core library itself does not link ROS):

```
source /opt/ros/jazzy/setup.bash
cmake -S . -B build && cmake --build build -j
./build/hello_world
```
