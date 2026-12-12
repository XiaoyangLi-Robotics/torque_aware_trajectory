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
config/       published per-axis limits, with their sources
hello/        stage 0 acceptance program
models/       the arm model, vendored so results do not depend on a pip
              package (see models/kuka_iiwa/PROVENANCE.md for where it
              came from and under which licences)
test/golden/  what the PyBullet prototype computes, recorded run by run;
              the C++ side is graded against these files
tools/        the exporter that produced them, run against the prototype
```

## Building

Needs ROS 2 Jazzy's binary packages for the maths libraries (they are plain
CMake packages; the core library itself does not link ROS):

```
source /opt/ros/jazzy/setup.bash
cmake -S . -B build && cmake --build build -j
./build/hello_world
```

### Versions, and why they are pinned

| package | version used here |
|---|---|
| pinocchio | 4.1.0 (`ros-jazzy-pinocchio`) |
| toppra (C++) | 0.6.11 (`ros-jazzy-toppra`) |
| coal | 3.0.3 (`ros-jazzy-coal`) |
| MoveIt 2 | 2.12.4 (`ros-jazzy-moveit`) |

The Docker image and CI pin these exact versions, for two reasons beyond
general hygiene:

* **toppra's Pinocchio backend compiles against a deprecated header
  path.** `toppra/constraint/joint_torque/pinocchio.hpp` includes
  `pinocchio/multibody/model.hpp`, which pinocchio 4 moved; what resolves
  it today is the compatibility tree under
  `include/pinocchio/deprecated/`, which `pinocchio::pinocchio_headers`
  still exports on its include path. When pinocchio drops that tree, that
  header stops compiling, and no version range would warn us first.
* **The prototype's Python toppra is 0.6.3, not 0.6.11.** The golden data
  in `test/golden/` came out of 0.6.3. Any alignment difference that
  cannot be explained otherwise should be checked against that gap first.
