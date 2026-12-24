# The library: layout, building, tests, speed

[Back to the README](../README.md)

## Layout

```
benchmark/    timing, against the prototype trial by trial
ci/           install, build and test scripts, shared by the Dockerfile
              and the GitHub Actions workflow; versions.env holds the pins
config/       published per-axis limits and rigid-body parameters, with
              their sources
hello/        a smoke test that pinocchio, coal and toppra install, link
              together and agree on the arm
include/tat/  the library's public headers
src/          the library
models/       the arm model, vendored so results do not depend on a pip
              package (see docs/provenance.md)
ros/          the ROS 2 and MoveIt 2 packages: torque_aware_trajectory_ros
              is the wrapper (a service and a planning adapter),
              torque_aware_demo is the MoveIt configuration and the
              runnable comparison; nothing outside ros/ depends on ROS
test/         the library's tests
test/golden/  what the PyBullet prototype computes, recorded run by run;
              the C++ side is graded against these files
tools/        the exporter that produced them, run against the prototype;
              and ur5_mujoco/, which compares the UR5's torques with
              MuJoCo's, and arm_survey/, which does that and times paths
              for nine arms; both by hand and not in CI
results/      what tools/arm_survey printed
```

## Building

The library needs pinocchio, coal and toppra. They come from ROS 2
Jazzy's binary packages, which are plain CMake packages, so the core
library does not link ROS:

```bash
source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DCMAKE_INSTALL_PREFIX=$PWD/install
cmake --build build -j --target install
ctest --test-dir build
```

`ci/build.sh` does that, and then builds the ROS packages against the
install. `ros/torque_aware_trajectory_ros/README.md` describes the
service and the adapter and how to configure them.

### Versions, and why they are pinned

| package | version | apt package |
| --- | --- | --- |
| pinocchio | 4.1.0 | `ros-jazzy-pinocchio` |
| toppra (C++) | 0.6.11 | `ros-jazzy-toppra` |
| coal | 3.0.3 | `ros-jazzy-coal` |
| MoveIt 2 | 2.12.4 | `ros-jazzy-moveit-*` |
| joint_trajectory_controller | 4.43.1 | `ros-jazzy-joint-trajectory-controller` |

The last one is not part of the golden alignment. It is the controller
whose interpolation the plugin certifies, pinned so that the test
comparing the library's copy with its compiled code compares against
a known release.

`ci/versions.env` is the one place these are written down. The Docker
image and CI install them and check what was installed. General hygiene
is one reason; two more are specific to this code:

* **toppra's Pinocchio backend compiles against a deprecated header
  path.** `toppra/constraint/joint_torque/pinocchio.hpp` includes
  `pinocchio/multibody/model.hpp`, which pinocchio 4 moved. What makes
  it compile today is the compatibility tree under
  `include/pinocchio/deprecated/`, which `pinocchio::pinocchio_headers`
  still puts on the include path. When pinocchio drops that tree, the
  header will stop compiling, and no version range would warn of it
  first.
* **The prototype's Python toppra is 0.6.3, not 0.6.11.** The golden
  data in `test/golden/` came out of 0.6.3. Any alignment difference
  that cannot be explained otherwise should be checked against that gap
  first.

### The tests

`ci/test.sh` runs all of them.

`ctest` runs sixteen in the library, and `colcon test` another 93 cases
in the wrapper package, eleven of them launching its launch file, and 11 in
the demo package. Three of the demo's
are built only where `joint_trajectory_controller` is installed, which
CI and the Docker image now do. Four of the library's check
one thing each against the prototype -- the spline fit, inverse
dynamics, the time-rescaling loop, and the feasibility rules -- three
check the pipeline, two check the rechecks, which the prototype does
not have, three check what is put in, limits, numbers and payload, one checks where
a violation is said to begin, one the payloads a motion allows, and one
certifies a second arm, and one the seven arms added for
[the survey](arm_survey.md):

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
| `controller_interpolation` | the controller's quintic meets every waypoint, the probes find its acceleration peaks, and stretching time scales it exactly; the cubic and the straight line it uses when waypoints carry less are chosen as it chooses them; the controller recheck is off unless asked for, and on 40 loaded trials it leaves the motion between the waypoints inside the torque limits on a 0.02 ms scan, never shortens anything, and refuses what gravity alone overloads; the four of ninety retimings that used to be too fast between their waypoints are inside the velocity limits too, scaled-down limits are held to as well, and what is left too fast is not certified |
| `limits` | limits reach the joint they name whatever order they come in, and are refused when a name is missing, extra, repeated or absent, or a number or the source is left out; only revolute joints with a range are accepted |
| `refusals` | NaN and infinity are refused wherever a number comes in -- limits, payload, centre of mass, inertias, times, positions, velocities, accelerations, settings -- and as a torque; waypoint times have to increase |
| `payload` | a payload hangs on a link the arm has, and ends up in the right place when that link is away from its joint and turned against it; torque is linear in its mass, and within 1e-10 Nm of what the URDF parser makes of the same load written into the URDF; a 5 kg tool in the URDF is the same as that tool carried, with and without an inertia file; inertias that are missing, negative, impossible or another arm's are refused |
| `first_violation` | the first moment over a torque or speed limit, or at which velocity steps, is the earliest and not the worst, and there is one exactly when the trajectory fails at that tolerance |
| `payload_range` | the masses that pass on a fixed timing: both ends pass and 3e-6 beyond them does not, every mass of a scan is judged as the range says, a counterweight gives a lower end above zero, and no payload, no upper bound and too fast are told apart |
| `ur5` | a Universal Robots UR5 with 3 kg: its torque stretched out level is what a hand calculation gives, the KUKA's limits are refused for it, a timing is certified within 150, 150, 150, 28, 28 and 28 Nm and 180 deg/s, all written down again in the test, and the same motion run faster is refused at one of those. The service, the plugin and the launch file are each tested with the same arm |
| `arms` | the other seven arms of [the survey](arm_survey.md): each loads with its rated payload, is held to its own published limits, written down again in the test, refuses the KUKA's, and gets one timing certified inside them |

The demo package's `test_controller_quintic` checks the library's
quintic, cubic and straight line against the controller's own compiled
interpolation. CI installs `joint_trajectory_controller` at the version
in `ci/versions.env`, builds with `TAT_REQUIRE_CONTROLLER=ON` so that a
missing controller fails the build instead of skipping the test, and
`ci/test.sh` fails unless all three of its cases ran.

The `feasibility` test exists because the recorded trials are not a complete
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
| `tat::Limits` | the published velocity and torque limits, each under the name of the joint it belongs to, read from `config/`; a model refuses limits that do not name exactly its joints, and 300 Nm on every joint is refused as the placeholder it is |
| `tat::RobotModel` | the arm, with a payload as a rigid link on the end effector, and `inverseDynamics` over it |
| `tat::CubicPath` | a piecewise cubic through joint space; fits with not-a-knot or clamped ends |
| `tat::SplineTrajectory` | turns TOPP-RA's answer into position against time |
| `tat::TimeParameterizer` | the solve: velocity, acceleration and torque constraints, Seidel, then the rescaling |
| `tat::TorqueChecker` | does this trajectory stay inside the actuator limits -- empty, loaded, or both -- and if not, when, on which axis and by how much it first goes over |
| `tat::payloadRange` | the payloads a trajectory passes with on the timing it has, from smallest to largest |
| `tat::ControllerRecheck` | the motion `joint_trajectory_controller` interpolates between the waypoints, probed every 0.1 ms, and the stretch that puts it inside the torque and velocity limits |
| `tat::CollisionChecker` | distance to the obstacles, and the trajectory-level recheck |
| `tat::TrajectoryCertifier` | all of it, from the planner's path to a verdict |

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
