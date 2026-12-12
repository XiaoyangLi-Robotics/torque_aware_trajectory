# torque_aware_trajectory

Torque and payload certification for a 7-axis arm, in C++17, with a thin
ROS 2 / MoveIt 2 layer on top.

The question it answers: **can this arm actually execute this trajectory,
given what its joints can produce and what it is carrying?** A path can be
collision-free and kinematically valid and still demand more torque than
an axis can deliver, and more so under payload. This library times the
trajectory so that it does not.

It began as a PyBullet prototype in a graduate course project. This
repository ports the certification half to C++, so it can run inside a
standard planning pipeline instead of beside one, and holds the port to
the prototype's recorded output number by number.

MoveIt's own OMPL RRTConnect planned the paths. Each path was timed two
ways from identical velocity, acceleration and torque limits, at a 7 kg
payload. The sixty-path sweep was run five times. MoveIt's stock time
parameterization produced a trajectory asking more than an axis could
deliver on **289 of 300** paths, by up to **4.9x the limit**. The
torque-aware one was over on **none**. Its trajectories took a median 8
to 10% longer.

![the demo running](ros/torque_aware_demo/results/rviz_demo.gif)

The GIF shows three scenes, each driven unloaded and then carrying 7 kg,
through a real `move_group` with `ros2_control` mock hardware. The
payload is a parameter on the running node, so nothing is restarted
between the two passes.

The library itself does not depend on ROS. It is a plain CMake package,
and the wrapper in `ros/` finds it with `find_package` like any other
dependency. That separation is deliberate.

## Architecture

```mermaid
flowchart TB
    subgraph mg["move_group (MoveIt 2, unchanged)"]
        direction LR
        planner["OMPL RRTConnect"]
        adapter["TorqueAwareTimeParameterization<br/>planning response adapter"]
        validate["ValidateSolution<br/>collision, at every 20 ms waypoint"]
        planner -- "geometric path" --> adapter
        adapter -- "timed trajectory" --> validate
    end
    validate --> mock["ros2_control<br/>mock_components"]

    subgraph wrap["torque_aware_trajectory_ros"]
        direction LR
        service["certify_trajectory node<br/>CertifyTrajectory.srv"]
        cert["Certification<br/>parameters, payload, scaling factors"]
        service --> cert
    end
    adapter --> cert

    subgraph core["libtorque_aware: C++17, no ROS"]
        direction LR
        spline["CubicPath<br/>not-a-knot spline"]
        topp["TimeParameterizer<br/>TOPP-RA, Seidel solver:<br/>velocity, acceleration, torque"]
        rescale["time rescaling<br/>velocity and acceleration"]
        check["TorqueChecker<br/>every output sample"]
        recheck{"over a limit?"}
        coll["CollisionChecker<br/>coal; library pipeline only"]
        model["RobotModel<br/>Pinocchio, payload link"]
        spline --> topp --> rescale --> check --> recheck
        recheck -- "yes: slow down by what<br/>the dynamics say, resample" --> check
        recheck -- "no" --> done(["certified trajectory,<br/>or a refusal saying why"])
        model -.-> topp
        model -.-> check
    end
    cert --> spline

    cfg[("config/<br/>published KUKA limits<br/>PyBullet rigid-body parameters")] -.-> model
    golden[("test/golden<br/>the PyBullet prototype's<br/>recorded output")] -. "graded against" .-> core
```

The plugin does one thing inside an otherwise stock pipeline. It
replaces the step that turns a geometric path into a timed trajectory.
Planning, collision validation and execution are MoveIt's and are left
as they are.

The torque recheck loop at the end is on in the plugin and off by
default in the library. With it off, the library computes exactly what
the prototype computed. The library's own collision check works on a
scene description built from a file. It is used by the library pipeline
and by the alignment tests, and is not offered to MoveIt. See "What the
plugin checks" below.

## Results inside MoveIt

`ros/torque_aware_demo` runs the whole thing:

* `move_group`;
* MoveIt's own OMPL RRTConnect;
* the three scenes the prototype used;
* `ros2_control` mock hardware;
* RViz.

The planner is untouched. This project does not plan paths, it times
them.

The measurement plans each of the prototype's sixty challenging queries
**once**, with no time parameterization in the pipeline at all. It then
hands that one path to both adapters, under identical settings:

* the same published velocity limits;
* the same 60 rad/s^2 acceleration limit;
* the same 0.02 s output sampling;
* both asked for the full limits.

The only thing the torque-aware adapter is given that the stock one is
not is the arm's dynamics.

MoveIt's planning does not repeat exactly from a seed, so the
measurement does not repeat exactly either. It was therefore run five
times with the same seed, 20261212, and the result is stated per run.
"Over the limit" means some sample asks some axis for more torque than
its published maximum, at a 7 kg payload. "Worst" is the highest
required torque found, as a multiple of that axis's limit.

| run | TOTG over the limit | TOTG worst | ours over the limit | ours worst | median ours / TOTG duration |
| --- | --- | --- | --- | --- | --- |
| 1 | 58 of 60 | 4.115x | 0 of 60 | 0.9998x | 1.099 |
| 2 | 58 of 60 | 4.115x | 0 of 60 | 0.9992x | 1.086 |
| 3 | 58 of 60 | 4.377x | 0 of 60 | 0.9992x | 1.089 |
| 4 | 58 of 60 | 4.215x | 0 of 60 | 0.9992x | 1.097 |
| 5 | 57 of 60 | 4.932x | 0 of 60 | 0.9996x | 1.077 |

All sixty queries were planned in every run. The torque-aware adapter
refused none of them. The per-run CSVs are in
`ros/torque_aware_demo/results/sweep/`.

A selection rule picked one query per scene in run 1: the median case,
not the worst. At 7 kg those three are:

| scene | TOTG duration | ours | peak torque, TOTG | peak torque, ours |
| --- | --- | --- | --- | --- |
| single_box | 0.702 s | 0.740 s | **197%** | 99.9% |
| large_box | 1.331 s | 1.434 s | **141%** | 96.4% |
| narrow_passage | 1.689 s | 1.796 s | **224%** | 97.3% |

These are the queries the GIF drives. The recorded run of the demo,
with every node's output, is in
`ros/torque_aware_demo/results/move_group_run.log`.
`ros/torque_aware_demo/README.md` covers the rest:

* how the queries were chosen;
* why the comparison is fair;
* the unloaded numbers.

**What the plugin does after TOPP-RA, and why.** TOPP-RA enforces the
torque constraint only at its gridpoints. The rescaling after it
stretches time for velocity and acceleration without looking at torque
again. So a sample landing between two gridpoints can come out over the
limit.

The plugin therefore checks torque once more on the samples it hands
back. If an axis is over, it slows the trajectory down by the amount the
dynamics say is needed, and checks again. This works because a time
scale leaves gravity alone and divides the inertial and Coriolis terms
by its square.

Over the five runs, that step touched 19 of the 300 paths:

* without it, those 19 would have been over by up to 8.8% and refused;
* with it, they were delivered at most 4.6% slower;
* the other 281 were untouched.

The step cannot rescue a path where gravity alone exceeds a limit, since
no speed helps there, and it does not pretend to: that is still a
failure, with its own message.

**What the plugin checks.** Torque, and only torque. Collision is
checked by MoveIt's `ValidateSolution` adapter, which runs after this
one against the live planning scene. The near-miss in an earlier live
run was caught there. The plugin also honours the request's velocity
and acceleration scaling factors. Those scale the kinematic limits and
never the torque ones.

## Alignment with the prototype

Every module was ported against the prototype's own recorded output, in
`test/golden/` (180 trials over three scenes, recorded by
`tools/export_golden.py`), and `ctest` grades the C++ side against it on
every build. Where the two cannot agree exactly, the test asserts a
tolerance chosen in advance, and prints how far apart they actually
are. The right-hand column is that printout, from a run of the tests at
the pinned versions:

| what is compared | on | asserted | measured, worst case |
| --- | --- | --- | --- |
| spline coefficients | 60 splines, 97 412 coefficients of each power | relative to each power's peak, < 1e-9 | 1.4e-14 |
| inverse dynamics | 1400 states each at 0, 2 and 7 kg | relative to max(\|tau\|, 1 Nm), < 1e-6 | 3.8e-14 (2.3e-13 Nm) |
| TOPP-RA duration, solver alone | 180 trials, on the prototype's own spline and gridpoints | relative, <= 1e-6 | 2.4e-7 |
| torque at each output sample, solver alone | 54 439 samples, empty and at 7 kg | within 0.1 Nm or 1e-3 relative | 0.033 Nm |
| trajectory duration, whole pipeline from waypoints | 180 trials | relative, <= 1e-4 | 1.8e-5 |
| peak torque utilization, whole pipeline | 360 (180 trials, two payloads) | absolute, <= 1e-3 | 4.5e-5 |
| torque certification verdict | 360 | identical, except where the prototype's utilization is within 0.99 to 1.01 | 360 of 360 identical |
| trajectory clearance to obstacles | 180 trials | ours minus theirs within [0, 1.05 mm] | 0.33 to 1.00 mm |
| trajectory-level collision verdict | 180 trials | identical, except within that margin of the 30 mm safety distance | 180 of 180 identical |
| link-to-obstacle distance, free space | 4510 rows | ours minus theirs within [0, 1.05 mm] | 0.26 to 1.00 mm |
| touching or not | 4800 rows | reported, not asserted | 2 differ, both with less than 0.5 mm of real clearance |
| feasibility rules the trials never reached | 15 constructed cases | identical, except within PyBullet's 2.1 mm pair margin | 2 differ, both inside it |

Three things about the table.

* **The two layers are there to tell errors apart.** The "solver alone"
  rows feed the C++ solver the prototype's own spline and gridpoints, so
  they measure TOPP-RA and nothing else. The "whole pipeline" rows start
  from the planner's waypoints, so they include every step before the
  solve. The residual in the solver-alone duration, 2.4e-7, has not
  been traced. The C++ toppra here is 0.6.11, the prototype's Python
  toppra is 0.6.3, and that version gap is the first suspect. It is not
  verified.
* **The millimetre is PyBullet's, not an error.** PyBullet reports the
  distance to each convex mesh inflated by a millimetre, and this
  library does not imitate that. The section on obstacle distance below
  explains it, measures it, and says what it means for the safety
  distance.
* **The last row exists because the recorded trials were not a complete
  test.** In none of the 180 did the arm leave its joint limits or fold
  onto itself. So those rules were ported from reading the prototype's
  source, and were then checked on configurations searched for until
  they trigger each rule. The cases include a pair touching by 0.7 mm,
  a joint a millirad outside its limit, and one exactly on it, which
  counts as inside. `test/golden/feasibility_cases.json` holds PyBullet's
  verdict on each.

The tests behind each row are listed under "The tests" below.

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

## Where the numbers hold, and where they do not

"Certified" here means certified against a model. These are the places
that model is known to differ from a real iiwa. None of them is hidden
in the code, and each is a reason not to read a utilization of 99.9% as
"safe on the robot".

* **The inertia parameters are PyBullet's, computed from the collision
  meshes.** The link masses come from the URDF. The inertia tensors do
  not come from KUKA or from any identification of a real arm. PyBullet
  recomputed them from the collision meshes as if each link were a
  solid of uniform density, and the prototype's numbers were produced
  with them. They are used here because the goal was to compute what
  the prototype computed (see "Five things that had to match" below).
  Against the URDF's own tensors the required torque differs by up to
  4 Nm, and a real arm will differ from both. The payload is a mass
  rigidly fixed at the flange with a negligible inertia tensor. Only
  the payloads with parameters in `config/kuka_iiwa_pybullet_inertia.yaml`
  are accepted: 0, 2 and 7 kg. Any other payload is refused rather than
  extrapolated.
* **Friction is not modelled.** Viscous and Coulomb friction are both
  zero. Real joints lose torque in the gearbox, so a real axis needs
  more torque than the model says for the same motion. The margin to
  the limit is therefore smaller than the reported utilization
  suggests.
* **It is not known whether the torque limits are peak or continuous
  ratings.** `config/kuka_iiwa_limits.yaml` holds KUKA's published
  "maximum torque" per axis: 176, 176, 110, 110, 110, 40 and 40 Nm. It
  records its sources, and neither source says which kind of rating
  this is.
  * If it is a short-term peak, a trajectory that sits near it for long
    or repeats in a cycle can still overheat a motor.
  * If it is a continuous rating, the certification is conservative.

  There is also no speed-dependent torque curve and no limit on torque
  rate. A test refuses the URDF's placeholder of 300 Nm on every axis.
* **Mock controller only. Verified in simulation only.** The MoveIt
  demo executes on `ros2_control`'s `mock_components`, which reports
  back exactly the state it was commanded. So there is no tracking
  error, no controller dynamics, no sensor noise and no real hardware
  anywhere in this repository. Nothing here says how a real iiwa would
  track these trajectories, and nothing here is a safety argument about
  a real cell.
* **The arm is rigid.** The joints are modelled as stiff, and the
  iiwa's joint elasticity is not represented.
* **Collision between output samples is not checked.** MoveIt's
  `ValidateSolution` checks the timed trajectory at its 20 ms waypoints.
  See "Future work".

## Reproducing it

### Every test, in Docker

```bash
docker build -t torque-aware-trajectory .
docker run --rm torque-aware-trajectory
```

The image starts from `ros:jazzy`, pinned by digest. It installs the four
libraries the alignment depends on at their pinned versions, and builds
the core library and both ROS packages. Running it runs `ci/test.sh`:

* the core library's `ctest`, with every golden alignment test;
* then `colcon test` for the two ROS packages.

It exits non-zero if anything fails.

**The image does not support the GUI demo.** It carries what building
and testing need, and nothing else: no RViz, no `move_group`
executable, no `ros2_control`, and no display. To run the demo or the
measurement, build natively, as described next.

GitHub Actions (`.github/workflows/ci.yml`) runs the same three scripts
in a container from the same image digest, so a green CI run and a
green `docker run` make the same claim.

### Natively, with the demo

On Ubuntu 24.04 with ROS 2 Jazzy from packages.ros.org:

```bash
sudo bash ci/install_deps.sh       # the pinned libraries, as the image does
sudo apt install ros-jazzy-desktop ros-jazzy-moveit \
                 ros-jazzy-ros2-control ros-jazzy-ros2-controllers
bash ci/build.sh                   # core library into ./install, then the ROS packages
bash ci/test.sh                    # every test

source ros/install/setup.bash
# the demonstration: move_group, RViz, mock hardware, the three scenes
ros2 launch torque_aware_demo demo.launch.py run:=true
# the measurement: times all sixty queries both ways, no GUI
ros2 launch torque_aware_demo compare.launch.py output_dir:=/tmp/out
python3 ros/torque_aware_demo/scripts/plot_torque_utilization.py /tmp/out
```

The second `apt install` line is what the demo needs on top of the
pinned libraries. It is how the machine these results came from was set
up, with MoveIt at 2.12.4, `ros2_control` at 4.50.0 and
`ros2_controllers` at 4.43.1. `ros/torque_aware_demo/README.md` says
what each launch file does and what to expect from it.

### When packages.ros.org has moved on

packages.ros.org serves only the newest build of each package. The day a
newer pinocchio, coal, toppra or MoveIt is released there, apt can no
longer install the pinned one.

`ci/install_deps.sh` does not let that pass silently. An apt pin that
matches nothing is ignored without a warning, which was checked: apt
installed 0.6.11 when asked for a toppra 0.6.10 it did not have. So
after installing, the script compares every pinned package with
`ci/versions.env`, and fails, naming the package, if any of them is
something else.

The fix is the ROS snapshot repository, which keeps dated copies of
packages.ros.org. Its 2026-11-16 snapshot,
`http://snapshots.ros.org/jazzy/2026-11-16/ubuntu`, lists exactly the
pinned build of all four. Its package index was read to check that.
Building the image against it has not been tried. Point apt at that
snapshot instead of packages.ros.org, following ROS's instructions for
the snapshot repository, which is signed with its own key, and the pins
will resolve again.

Do not fix it by bumping `ci/versions.env`. The golden alignment was
measured against these versions, and a new version needs the alignment
tests rerun and their output read, not just passed.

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
              package (see "Model provenance and licences")
ros/          the ROS 2 and MoveIt 2 packages: torque_aware_trajectory_ros
              is the wrapper (a service and a planning adapter),
              torque_aware_demo is the MoveIt configuration and the
              runnable comparison; nothing outside ros/ depends on ROS
test/         the library's tests
test/golden/  what the PyBullet prototype computes, recorded run by run;
              the C++ side is graded against these files
tools/        the exporter that produced them, run against the prototype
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

## Future work

* **Check collision between the output samples, against MoveIt's own
  scene.** MoveIt's `ValidateSolution` checks the timed trajectory at
  its waypoints, 20 ms apart, and not the motion between them. OMPL
  checked the path more finely before timing. But the timed trajectory
  follows a spline through that path, not the straight segments OMPL
  checked. The next step is a denser check between samples, done in the
  plugin or right after it, against the `move_group`'s live planning
  scene.

  It should not be done with the library's own collision checker. That
  checker works on a scene description built from a file. Running it
  inside MoveIt would put two descriptions of the same cell in one
  pipeline, able to disagree, with no way to say which is right.
* **Narrow the limits listed above.** In order of how much each would
  change the answer:
  * identified dynamic parameters for a real arm, in place of
    PyBullet's;
  * a friction model;
  * the rating behind each torque limit, peak or continuous, with a
    thermal budget if it is a peak.

## Model provenance and licences

The arm model is vendored under `models/kuka_iiwa/`.
`models/kuka_iiwa/PROVENANCE.md` has the details. In short:

* `model.urdf` and `meshes/` are copied verbatim from **pybullet_data**,
  pybullet 3.2.7, `kuka_iiwa/`. That is the model the prototype loaded,
  so both sides compute on the same geometry and masses.
* The URDF carries its own BSD 3-clause header, kept intact: Copyright
  (c) 2015, Robert Krug and Todor Stoyanov, AASS Research Center, Örebro
  University. The header records that it was generated from the
  `lbr_iiwa` xacro and edited for Bullet.
* Bullet's files, pybullet_data included, are under the zlib licence.
  `models/kuka_iiwa/LICENSE.bullet.txt` is that licence as shipped with
  pybullet 3.2.7.
* `meshes/convex/` and `model_convex_collision.urdf` were generated here
  by `tools/make_collision_hulls.py`, as the convex hulls of those
  meshes. Being derived from them, they carry the same two licences.
* The URDF's actuator limits are placeholders: 300 Nm and 10 rad/s on
  every axis. They are not used. The limits in `config/` are KUKA's
  published figures, with their sources cited in the file.

KUKA and LBR iiwa are KUKA's names for its robot. This project is not
affiliated with or endorsed by KUKA.

## Licence

The code, configuration and documentation written for this repository
are under the BSD 3-Clause licence; see `LICENSE`. The files under
`models/kuka_iiwa/` are third-party and keep their own licences, as
listed above.
