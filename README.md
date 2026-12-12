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

Status: **stage 4** -- the core library computes what the prototype
computed; a ROS 2 package wraps it as a certification service and a
MoveIt planning response adapter; and a demo package runs the whole
thing inside a real `move_group`, against the prototype's own scenes.

Paths planned by MoveIt's own OMPL RRTConnect were timed both ways from
identical velocity, acceleration and torque limits, at a 7 kg payload.
Over five runs of a sixty-path sweep, MoveIt's stock time
parameterization produced a trajectory asking more than an axis could
deliver on **289 of 300**, by up to **4.9x the limit**. The
torque-aware one was over on **none**, at a median 8 to 10% longer
duration. See `ros/torque_aware_demo/README.md`.

![the demo running](ros/torque_aware_demo/results/rviz_demo.gif)

Three scenes, each driven unloaded and then carrying 7 kg, through a
real `move_group` with `ros2_control` mock hardware. The payload is a
parameter on the running node: nothing is restarted between the two
passes.

The library itself still does not depend on ROS. It is a plain CMake
package; the wrapper in `ros/` finds it with `find_package` like any
other dependency, which is the arrangement, not an accident.

On the prototype's own 180 trials the two agree on trajectory
duration to 1.8e-5 relative, on required torque to 3.3e-5 relative, on
all 360 torque certification verdicts, and on all 180 trajectory-level
collision verdicts.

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
ros/          the ROS 2 and MoveIt 2 packages: torque_aware_trajectory_ros
              is the wrapper (a service and a planning adapter),
              torque_aware_demo is the MoveIt configuration and the
              runnable comparison; nothing above this line depends on ROS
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

For the ROS wrapper, install the library somewhere first and point
colcon at it; `ros/torque_aware_trajectory_ros/README.md` has the
commands and describes the service and the adapter.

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

### The tests

`ctest` runs eight in the library, and `colcon test` another 33 cases
in the wrapper package and 8 in the demo package. Four of the
library's check one thing each against the prototype -- the spline
fit, inverse dynamics, the time-rescaling loop, and the feasibility
rules -- three check the pipeline, and one checks the torque recheck,
which the prototype does not have:

| test | what it holds to account |
|---|---|
| `spline` | the not-a-knot fit, against Python's coefficients |
| `inverse_dynamics` | torque at 0, 2 and 7 kg, against PyBullet's |
| `time_rescaler` | the rescaling loop, on its own |
| `parameterization_strict` | the solver alone: the prototype's own spline coefficients, gridpoints and Seidel solver, so only the solve is being compared |
| `pipeline` | the whole thing from waypoints, including the collision recheck, on all 180 recorded trials |
| `collision` | 4800 recorded link-to-obstacle distances |
| `feasibility` | the rules the 180 trials never reached: joint limits, self-collision, and the safety distance |
| `torque_recheck` | off unless asked for; on 40 loaded trials it leaves none over the limit, never shortens a trajectory and leaves the ones already inside untouched; and it refuses, without iterating, a path that gravity alone overloads |

That last one exists because the recorded trials are not a complete
test. On all 180 of them the arm stayed inside its limits and never
folded onto itself, so two of the four feasibility rules were ported
from reading the prototype's source and never checked against its
behaviour. `test/golden/feasibility_cases.json` holds fifteen
configurations searched for until they trigger each rule -- including a
pair touching by 0.7 mm, a joint a millirad outside its limit, and one
exactly on it, which is inside -- with PyBullet's verdict on each.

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

## Obstacle distance: PyBullet's millimetre

The prototype's distances come from PyBullet, and PyBullet does two
things to them that have to be accounted for before the two sides can be
compared at all.

**It collides the convex hull of each link's mesh**, not the mesh: it
has no concave collision for a moving body. coal uses whatever mesh it
is handed, so the hulls are computed offline by
tools/make_collision_hulls.py with scipy's ConvexHull (qhull) and
committed under models/kuka_iiwa/meshes/convex/, with
model_convex_collision.urdf pointing at them. Those hulls match the ones
PyBullet simulates to **34 um**, measured as the largest difference of
the two support functions over 4000 directions.

**It inflates every convex-mesh shape by a millimetre** and reports the
distance to the inflated shape. Measured rather than inferred: on a cube
at four separations, through both createCollisionShape and loadURDF,
PyBullet's reported distance was short by 1.000e-3 m every time, while
box against box was exact to the last bit. coal's own mesh-to-box
distance is exact to 1e-11 on the same cube.

So in free space our distances are larger than PyBullet's by more than
nothing and no more than a millimetre -- over the 4510 recorded rows
where both sides see clearance, by 0.26 to 1.00 mm, median 0.74 mm. That
is asserted as a bound rather than smoothed over with a tolerance. Two
of the 4800 rows disagree about whether a link is touching at all, and
both have less than half a millimetre of real clearance, so the
millimetre decides them.

**What this means for the safety distance.** coal computes the exact
distance between the geometry it is given; PyBullet reports the distance
to a shape it has inflated by a millimetre. So the prototype, asked for
a 30 mm safety distance, was in effect enforcing about 31 mm -- and
about 32 mm between two links, since a self-collision pair is inflated
on both sides. **This library does not imitate that margin.** Asked for
30 mm it enforces 30 mm, which is what the number is supposed to mean.
If you want the extra millimetre, or ten, ask for it: raise the safety
distance. A margin buried in the geometry engine is not a safety
property you can reason about, and one that only appears for meshes is
worse -- it would silently vanish the day a link is modelled as a box.

**Between two links there is no depth at all.** coal returns exactly
zero for two intersecting meshes, whether they overlap by a micron or by
a centimetre: three of the recorded self-collision cases, at true depths
of 12.9 and 13.1 mm, all come back as zero. Self-collision is therefore
a yes or no here and not a measurement, which is all the rule asks of
it. Mesh against box does give a depth, which is why the obstacle
numbers below exist at all.

**Penetration depth is not compared.** On the 288 rows where both sides
agree a link is inside an obstacle, the depths differ by a median of
29 mm and up to 199 mm. Each engine recovers a depth with its own
search rather than reading it off the geometry, and nothing in a
certification depends on the number: what matters is the sign, which is
asserted.


## How fast it is, and against what

The prototype's benchmark CSVs time its planners, not its time
parameterization, so there was nothing recorded to compare against.
tools/time_python_parameterization.py and benchmark/ replay the same 180
paths with the same limits, and time the same span of work on each side:
prepare the path, fit the spline, build the constraints, solve, rescale
and sample.

Best of three runs each, 180 trials:

| condition | the prototype | this library |
| --- | --- | --- |
| all 180 | 57.0 ms | 26.7 ms |
| no torque constraint | 41.4 ms | 7.2 ms |
| torque, empty | 72.2 ms | 29.8 ms |
| torque, 7 kg | 62.5 ms | 31.0 ms |

**That is 2.1x overall, and it is a cross-environment measurement**: the
prototype ran on Windows with PyBullet's inverse dynamics, this library
under WSL2 with pinocchio's, on the same machine but not in the same
environment. Treat it as an order of magnitude, not a benchmark. The
honest reading is that most of the prototype's time is already inside
compiled code -- toppra's solver and scipy's spline -- so there was not
an order of magnitude to win, and without a torque constraint, where the
Python layer does the most per gridpoint, the gap is 5.8x.


## What it changes inside MoveIt

`ros/torque_aware_demo` runs the whole thing: `move_group`, MoveIt's own
OMPL RRTConnect, the three scenes the prototype used, `ros2_control`
mock hardware, and RViz. The planner is untouched -- this project does
not plan paths, it times them. One command brings it all up and drives
it:

```bash
ros2 launch torque_aware_demo demo.launch.py run:=true
```

The recorded run of that command, with every node's output, is in
`ros/torque_aware_demo/results/move_group_run.log`.

The measurement plans each of the prototype's sixty challenging queries
**once**, with no time parameterization in the pipeline at all, and
hands that one path to both adapters. Both get the same published
velocity limits, the same 60 rad/s^2, the same 0.02 s output sampling,
and both are asked for the full limits. The only thing the torque-aware
one is given that the stock one is not is the arm's dynamics.

At a 7 kg payload, on the recorded run:

| scene | TOTG duration | ours | peak torque, TOTG | peak torque, ours |
| --- | --- | --- | --- | --- |
| single_box | 0.702 s | 0.740 s | **197%** | 99.9% |
| large_box | 1.331 s | 1.434 s | **141%** | 96.4% |
| narrow_passage | 1.689 s | 1.796 s | **224%** | 97.3% |

Those are the three queries the selection rule picked -- the median
case in each scene, not the worst.

The measurement does not repeat exactly, because MoveIt's planning does
not repeat exactly from a seed. So it was run five times, and the
conclusion is stated per run rather than as an adjective:

| run | TOTG over the limit | TOTG worst | ours over the limit | ours worst | median ours / TOTG |
| --- | --- | --- | --- | --- | --- |
| 1 | 58 of 60 | 4.115x | 0 of 60 | 0.9998x | 1.099 |
| 2 | 58 of 60 | 4.115x | 0 of 60 | 0.9992x | 1.086 |
| 3 | 58 of 60 | 4.377x | 0 of 60 | 0.9992x | 1.089 |
| 4 | 58 of 60 | 4.215x | 0 of 60 | 0.9992x | 1.097 |
| 5 | 57 of 60 | 4.932x | 0 of 60 | 0.9996x | 1.077 |

**What the plugin does after TOPP-RA, and why.** TOPP-RA enforces the
torque constraint at its gridpoints; the rescaling after it stretches
time for velocity and acceleration without looking at torque again;
a sample landing between two gridpoints can come out over. The plugin
checks torque once more on the samples it hands back and, if an axis
is over, slows the trajectory down by the amount the dynamics say is
needed and checks again. Without that step 19 of the 300 would have
been over, by up to 8.8%, and refused; with it they are delivered at
most 4.6% slower, and the other 281 are untouched. It cannot rescue a
path where gravity alone exceeds a limit -- no speed helps there -- and
it does not pretend to: that is still a failure.

That step is on in the plugin and off in the library, whose alignment
with the prototype is unchanged.

**What the plugin does not check.** Collision. MoveIt's
`ValidateSolution` adapter does that, after this one, against the live
planning scene; the near-miss in the recorded live run was caught
there. The plugin also honours the request's velocity and acceleration
scaling factors, which scale the kinematic limits and never the torque
ones.
