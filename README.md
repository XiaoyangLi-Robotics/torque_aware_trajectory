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

Status: **stage 2** -- the core library computes what the prototype
computed. On the prototype's own 180 trials the two agree on trajectory
duration to 1.8e-5 relative, on required torque to 3.3e-5 relative, and
on all 360 certification verdicts. No ROS layer yet.

## Layout

```
benchmark/    timing, against the prototype trial by trial
config/       published per-axis limits and rigid-body parameters, with
              their sources
hello/        stage 0 acceptance program
include/tat/  the library's public headers
src/          the library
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

## What the library does, class by class

| class | what it is for |
| --- | --- |
| `tat::Limits` | the published per-axis velocity and torque limits, read from `config/`, which refuses a 300 Nm entry |
| `tat::RobotModel` | the arm, with a payload as a rigid link on the end effector, and `inverseDynamics` over it |
| `tat::CubicPath` | a piecewise cubic through joint space; fits with not-a-knot or clamped ends |
| `tat::SplineTrajectory` | turns TOPP-RA's answer into position against time |
| `tat::TimeParameterizer` | the solve: velocity, acceleration and torque constraints, Seidel, then the rescaling |
| `tat::TorqueChecker` | does this trajectory stay inside the actuator limits -- empty, loaded, or both |
| `tat::CollisionChecker` | distance to the obstacles, and the trajectory-level recheck |
| `tat::TrajectoryCertifier` | all of it, from the planner's path to a verdict |

## Five things that had to match, and did not at first

Each of these was found by measuring against the recorded prototype
output, and each one moved the answer far more than its description
suggests. They are the reason the golden data exists.

1. **PyBullet ignores the URDF's inertia tensors.** `p.loadURDF`
   without `URDF_USE_INERTIA_FROM_FILE` keeps each link's mass and
   recomputes its inertia from the collision mesh. Link 1's tensor goes
   from (0.1, 0.09, 0.02) in the file to (0.045, 0.041, 0.025) in the
   simulator. Building the pinocchio model from the URDF's own tensors
   left required torque off by up to 4 Nm; rebuilding it from what
   PyBullet actually used brought the error to 2e-13 Nm.
   `config/kuka_iiwa_pybullet_inertia.yaml` carries those values and
   `tools/write_inertia_config.py` regenerates it from the golden data.
2. **toppra's Python and C++ sides read a solution differently.** The
   solver returns a path velocity per gridpoint; Python's default
   parametrizer fits a cubic spline through the gridpoints in time,
   while toppra's C++ side offers only piecewise-constant path
   acceleration. The two agree on position to 1e-7 rad and on duration
   to 2e-8 s, and differ by up to 4 rad/s^2 in acceleration -- which the
   rescaling downstream turns into several per cent of duration, because
   it keys off the largest acceleration. `tat::SplineTrajectory` is a
   port of the Python one.
3. **Fused multiply-add changes a resampling decision.** GCC contracts
   `sum += d*d` into one instruction by default, which is more accurate
   and therefore different. A path segment whose length divides exactly
   into the resampling spacing came out one ulp long and gained a
   waypoint, moving every spline knot after it. The library is built
   with `-ffp-contract=off`.
4. **Boost.JSON's default number parsing is approximate.** It is
   allowed to land one ulp from the nearest double and does. Two joint
   values read that way were enough to insert that same extra waypoint.
   The golden reader asks for `number_precision::precise`.
5. **Summation order shows through a `ceil`.** Eigen may add the squares
   of a difference vector in a vectorized order; numpy, as the prototype
   calls it, adds them in index order. On this data a segment length
   lands within 1e-9 of a whole multiple of the spacing on 66 of 180
   trials, so the last bit decides whether a waypoint is inserted. The
   length is summed explicitly, in index order.

## Where the port is not yet equal to the prototype

**Obstacle distance.** PyBullet collides a dynamic body using the convex
hull of each link's mesh; coal here uses the mesh itself. Our distances
are therefore never smaller: over the 4800 recorded distances the median
difference is 0.77 mm and the largest is 188 mm, and 4 of them disagree
on whether a link is touching at all. Larger distances are the
optimistic direction, so this is not safe to leave as it is. coal in
this install was built without qhull -- `convexHull` is declared in its
headers and absent from the library -- so the fix is either hulls
computed offline and vendored as meshes, or a margin derived from the
measurement above. Not decided yet.
