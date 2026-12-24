# torque_aware_trajectory

[![CI](https://github.com/XiaoyangLi-Robotics/torque_aware_trajectory/actions/workflows/ci.yml/badge.svg)](https://github.com/XiaoyangLi-Robotics/torque_aware_trajectory/actions/workflows/ci.yml)

A MoveIt 2 time-parameterization plugin, on a ROS-free C++17 core,
that times a planned path so no joint of the arm is asked for more torque
or more speed than its limits allow, under payload. The MoveIt results
here are for a 7-axis KUKA LBR iiwa 7 R800; it takes
[any serial arm of revolute joints](#use-it-with-your-robot), and its core
has been run on [nine](#nine-arms).

![the demo running](ros/torque_aware_demo/results/rviz_demo.gif)

*Recorded on 12 December 2026, before the plugin held torque and speed to
their limits between the waypoints as well. It is here only to show the
workflow; for the numbers, go by the figures and tables below.*

## Torque on one path, at 7 kg

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="ros/torque_aware_demo/results/headline_large_box_7kg_dark.png">
  <img alt="Highest axis torque as a percentage of its limit, against time, on one path at 7 kg, as joint_trajectory_controller executes it: MoveIt TOTG peaks at 201 % and finishes in 1.21 s; this plugin peaks at 94.5 % and finishes in 1.36 s." src="ros/torque_aware_demo/results/headline_large_box_7kg_light.png">
</picture>

On the same planned path, MoveIt's TOTG asks one axis for 201 % of its
torque limit; this plugin stays under 100 % and arrives 0.16 s later.
In speed, TOTG peaks at 102.7 % of an axis's limit and this plugin at
95.8 %.
Both curves are the motion `joint_trajectory_controller` executes from
each method's waypoints: its interpolation between them, every 1 ms and
at every waypoint.

The query was picked by rule, not by eye: `large_box` trial 4. In each
scene the rule takes the recorded query whose 7 kg duration difference
between the two methods is closest to that scene's median. Of the three
scenes' picks, this one's difference, 0.103 s, is the median of the
three. MoveIt does not plan the same path twice for a query, even from
the same seed, so this is a fresh plan of that query, and its path is
recorded beside the curves in
[`results/curves_executed/`](ros/torque_aware_demo/results/curves_executed/).
Each curve is the highest of the seven axes' utilizations at each
instant. The figure here before was another plan of the same query, at
362 % against 99.5 %. The plugin's curve in it was itself 1.1 % over a
speed limit, which nothing checked then. [docs/results.md](docs/results.md#full-torque-curves) has every
axis, unloaded and at 7 kg, for all three scenes.

## Results

The same sixty OMPL paths were timed both ways, from identical
velocity and acceleration limits, at a 7 kg payload. Each result was
judged on the motion `joint_trajectory_controller` executes from it:
the controller's own interpolation code, release 4.43.1, run between
the delivered waypoints every 1 ms and at every waypoint. Both methods
are held to the same published torque and velocity limits, with no
tolerance. The sweep was run five times:

| run | TOTG over torque | worst | TOTG over speed | worst | ours over torque | worst | ours over speed | worst | median ours / TOTG duration |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 59 of 60 | 5.160x | 59 of 60 | 1.036x | 0 of 60 | 0.9992x | 0 of 60 | 0.9990x | 1.165 |
| 2 | 59 of 60 | 4.604x | 60 of 60 | 1.037x | 0 of 60 | 0.9992x | 0 of 60 | 0.9990x | 1.138 |
| 3 | 59 of 60 | 5.413x | 58 of 60 | 1.043x | 0 of 60 | 0.9989x | 0 of 60 | 0.9990x | 1.143 |
| 4 | 59 of 60 | 5.211x | 60 of 60 | 1.040x | 0 of 60 | 0.9998x | 0 of 60 | 0.9990x | 1.165 |
| 5 | 59 of 60 | 4.807x | 59 of 60 | 1.034x | 0 of 60 | 0.9989x | 0 of 60 | 0.9990x | 1.143 |

"Worst" is the highest value found, as a multiple of that axis's limit.
TOTG's speed excess is small, at most 4.3 %, and all of it is between
its waypoints: at the waypoints themselves it never exceeds a velocity
limit.

**What changed from the previous version of this table.** It judged
torque alone, and the plugin did not check its own speed between the
waypoints; it was up to 1.6 % too fast on some recorded paths. It now
slows those down. The torque columns say what they said: TOTG over on
59 of 60 at up to 4.6x to 5.4x, the plugin on none. The median duration
ratio was 1.133 to 1.167 and is 1.138 to 1.165. The paths are new plans
in every run, so that difference is mostly planning; what the fix itself
costs, on identical paths, is in
[docs/torque_and_speed_results.md](docs/torque_and_speed_results.md#what-the-fix-changed-on-identical-paths).

### Against TOTG with its acceleration derated

A fairer opponent than stock TOTG is TOTG with its acceleration turned
down until the arm stops exceeding its limits. The derating factors
were fitted on the sixty queries above (the tuning set), at 7 kg, on
torque: one global factor, k = 0.083, and, separately, one per axis.
They were then frozen and tested on sixty **new** challenging queries
(the test set), generated by the prototype's own rule with a different
seed. The two sets do not overlap. The hypotheses, the decision rules
and the tuning procedure were
[pre-registered in a commit of their
own](https://github.com/XiaoyangLi-Robotics/torque_aware_trajectory/commit/9cc327e3ecee9499e1746d6d6d7070a8e45ad713),
before any derated timing had been judged this way. This table is a
rerun with the same frozen factors and speed added to what is judged;
that addition was not pre-registered.

On the test set, five runs, each cell the range across the runs.
Duration is the median, over the sixty queries, of each method's
duration divided by stock TOTG's on the same path:

| payload | method | over torque | worst | over speed | worst | duration / TOTG |
| --- | --- | --- | --- | --- | --- | --- |
| 7 kg | MoveIt TOTG | 59 to 60 of 60 | 5.0113x to 5.9902x | 59 to 60 of 60 | 1.0398x to 1.0544x | 1 |
| 7 kg | TOTG, global derating | 0 of 60 | 0.8803x to 0.9539x | 51 to 57 of 60 | 1.0032x to 1.0033x | 1.557 to 1.640 |
| 7 kg | TOTG, per-axis derating | 1 to 4 of 60 | 1.0005x to 1.4876x | 53 to 57 of 60 | 1.0093x to 1.0191x | 1.351 to 1.419 |
| 7 kg | this plugin | **0 of 60** | 0.9988x to 0.9992x | **0 of 60** | 0.9990x to 0.9994x | 1.112 to 1.150 |
| 0 kg | MoveIt TOTG | 21 to 29 of 60 | 1.8032x to 1.9173x | 59 to 60 of 60 | 1.0398x to 1.0544x | 1 |
| 0 kg | TOTG, global derating | 0 of 60 | 0.3874x to 0.4051x | 51 to 57 of 60 | 1.0032x to 1.0033x | 1.557 to 1.640 |
| 0 kg | TOTG, per-axis derating | 0 of 60 | 0.4131x to 0.4470x | 53 to 57 of 60 | 1.0093x to 1.0191x | 1.351 to 1.419 |
| 0 kg | this plugin | **0 of 60** | 0.9986x | **0 of 60** | 0.9990x to 0.9994x | 1.041 to 1.051 |

* **Time:** the plugin's median duration at 7 kg is 0.700 to 0.712 of
  TOTG-global's, about 30 % less. At 0 kg, the derating tuned for 7 kg
  makes TOTG-global 1.50 to 1.57 times slower than the plugin.
* **Global derating holds torque.** Checked every 1 ms it was over a
  torque limit on no test query in any run; in the previous version it
  was over on one, in one run. Checked every 0.1 ms it is over on one,
  in one run, at 1.020x. On torque alone, this rerun does not show it
  going over the way the previous one did.
* **Its speed excess is real but tiny,** at most 0.33 %. Slowing it down
  by that much would clear it and cost almost nothing, so read those 51
  to 57 as the zero tolerance, not as a danger. What derating costs is
  time.

The per-run numbers, what is different from the previous version, an
exploratory replan of the tuning set and a 0.1 ms check are in
[docs/torque_and_speed_results.md](docs/torque_and_speed_results.md).
The previous version, on torque alone and with the tuning, is
[docs/derating_controller_results.md](docs/derating_controller_results.md);
its pre-registration is
[docs/derating_controller_preregistration.md](docs/derating_controller_preregistration.md).
The first version, judged at the 20 ms samples, is
[docs/derating_results.md](docs/derating_results.md).

### Fixed: torque and speed between the waypoints

**The problem.** The plugin's zero used to be checked only at its
20 ms waypoints. Between them, `joint_trajectory_controller` fits a
quintic per segment, and that motion went over the limit on 51 to 55
of 60 test queries at 7 kg, checked every 1 ms through the controller's
own code. The cause is that the time-optimal profile switches
acceleration inside a single waypoint interval.

**The fix.** The plugin now certifies the motion the controller
executes:

1. After the waypoint checks, it evaluates the controller's quintic
   between every pair of waypoints, every 0.1 ms.
2. Where any axis is over, it slows the whole trajectory down on the
   same waypoints, by the factor that tau(s) = g + (tau - g) / s^2
   gives.
3. It repeats until that motion is inside every limit.

Probing every 1 ms plus each axis's acceleration peaks was six times
cheaper, but left up to 2 of 60 over when checked every 0.02 ms. The
library's copy of the quintic matches the controller's compiled code,
and CI checks that against the controller pinned in `ci/versions.env`.

**Speed, later.** That recheck looked at torque alone, and could pass a
motion that was too fast between its waypoints. It now looks at both,
and slows down by whichever needs more, or refuses if it runs out of
iterations. The limits are the request's, so a
`max_velocity_scaling_factor` below 1 holds between the waypoints too.

**The result.** Checked as above, the plugin is now over neither torque
limits nor velocity limits on any of the 60, at 0 and at 7 kg, in every run.

**The cost**, on the test set, when the torque part was added:

* **Duration:** the median duration over TOTG rose from 1.074–1.088
  to 1.125–1.146 at 7 kg, about 5 % longer. At 0 kg it rose from
  1.029–1.038 to 1.041–1.051, about 1 %.
* **Computation:** a median 55 to 71 ms per `adapt()` call (P95 72 to
  96 ms), up from 44 to 50 ms. Measured again with
  speed checked too: 58 to 73 ms (P95 73 to 92 ms).

**What it still does not cover:**

* it has not been run on a real controller;
* the motion from the arm's measured state to the first waypoint, when
  the two differ, is not checked;
* only `joint_trajectory_controller`'s default spline interpolation is
  modelled, not its other interpolation methods or other controllers.

Details: [docs/followup_results.md](docs/followup_results.md),
sections 4 and 5.

**Sending your own trajectory to the service.** The `certify_trajectory`
service judges a trajectory on the motion the controller would execute
from it, and the controller picks its interpolation from what the
points carry:

* **Positions only: refused.** The controller moves in a straight line
  from point to point, so wherever the path bends, the velocity jumps
  in zero time. No arm can follow that, and no torque limit holds
  through it, so such a trajectory is never certified.
* **What to send instead:** velocities and accelerations with every
  point. The controller then fits a quintic between the points, and
  that quintic is what gets judged.

`controller_recheck` is read when the node starts. Changing it with
`ros2 param set` has no effect until the node is restarted; only
`payload_kg` can be changed on a running node.

## Nine arms

The core library on nine arms whose makers publish torque limits, each with
its rated payload: 60 random joint paths, timed without torque limits and then
torque-aware. This is not a MoveIt run, and not a comparison between arms.

| arm | payload | without torque limits, over torque at 60 rad/s^2 | at 10 rad/s^2 | torque-aware, over torque or speed | time it costs at 60 / 10 rad/s^2 |
| --- | --- | --- | --- | --- | --- |
| UR3e | 3 kg | 53 of 60, up to 3.06x | 3 of 60, up to 1.16x | **0 of 60** | 8 % / 0 % |
| UR5 (CB3) | 5 kg | 51 of 60, up to 4.92x | 7 of 60, up to 1.23x | **0 of 60** | 11 % / 0 % |
| UR5e | 5 kg | 54 of 60, up to 5.42x | 12 of 60, up to 1.34x | **0 of 60** | 12 % / 0 % |
| UR10e | 12.5 kg | 60 of 60, up to 9.25x | 40 of 60, up to 2.40x | **0 of 60** | 32 % / 4 % |
| UR16e | 16 kg | 59 of 60, up to 5.55x | 20 of 60, up to 1.68x | **0 of 60** | 15 % / 0 % |
| Franka FER (Panda) | 3 kg | 57 of 60, up to 4.22x | 9 of 60, up to 1.35x | **0 of 60** | 12 % / 0 % |
| Franka FR3 | 3 kg | 60 of 60, up to 4.65x | 21 of 60, up to 1.56x | **0 of 60** | 19 % / 0 % |
| KUKA iiwa 7 R800 | 7 kg | 60 of 60, up to 4.91x | 15 of 60, up to 1.30x | **0 of 60** | 11 % / 0 % |
| KUKA iiwa 14 R820 | 14 kg | 60 of 60, up to 4.87x | 10 of 60, up to 1.42x | **0 of 60** | 9 % / 0 % |

On all nine, torque agrees with MuJoCo's to 2.7e-12 Nm. The rules, which were
written before the run, every table, and what the numbers do not say:
[docs/arm_survey.md](docs/arm_survey.md).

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
        ctrl["ControllerRecheck<br/>torque and speed on the<br/>controller's quintic, every 0.1 ms"]
        ctrlq{"over a limit?"}
        coll["CollisionChecker<br/>coal; library pipeline only"]
        model["RobotModel<br/>Pinocchio, payload link"]
        spline --> topp --> rescale --> check --> recheck
        recheck -- "yes: slow down by what<br/>the dynamics say, resample" --> check
        recheck -- "no" --> ctrl --> ctrlq
        ctrlq -- "yes: stretch time on<br/>the same samples" --> ctrl
        ctrlq -- "no" --> done(["certified trajectory,<br/>or a refusal saying why"])
        model -.-> topp
        model -.-> check
    end
    cert --> spline

    cfg[("config/<br/>published KUKA limits<br/>PyBullet rigid-body parameters")] -.-> model
    golden[("test/golden<br/>the PyBullet prototype's<br/>recorded output")] -. "graded against" .-> core
```

## Quick Start

Every test, the golden alignment against the original PyBullet
prototype included, in one command:

```bash
docker build -t torque-aware-trajectory . && docker run --rm torque-aware-trajectory
```

Natively, on Ubuntu 24.04 with ROS 2 Jazzy:

```bash
sudo bash ci/install_deps.sh       # the pinned libraries, as the image does
sudo apt install ros-jazzy-desktop ros-jazzy-moveit \
                 ros-jazzy-ros2-control ros-jazzy-ros2-controllers
bash ci/build.sh                   # core library into ./install, then the ROS packages
bash ci/test.sh                    # every test
```

## Use it with your robot

The defaults are the KUKA's, and only for the KUKA. Another arm has to be
described, and anything left out is refused, not filled in. It needs four
things:

1. **A URDF** whose links have real masses and inertias, and whose moving
   joints are all revolute with a range. A gripper's moving joints are not
   the arm's: fix them. What is fixed to the arm counts as part of it.
2. **A limits file**, with the published torque and velocity limit of
   every joint under that joint's name, and where the numbers come from.
   [`config/ur5_limits.yaml`](config/ur5_limits.yaml) is an example to
   copy. Limits are never read from the URDF, where they are often
   placeholders. If your arm's torque limits are not published, there is
   nothing to certify against: do not guess them.
3. **Where the inertias come from:** `inertia_yaml:=urdf` for the ones in
   the URDF, or a file of your own.
4. **The payload:** its mass, the link it is fixed to, and its centre of
   mass in that link's frame, in metres. `payload_kg:=0` if there is none.
   Without `payload_inertia_per_kg_m2` it is a point mass, which asks less
   torque than a real load.

The tests do this with a second arm, a Universal Robots UR5 with 3 kg, and
CI runs them. From the root of this repository, once built:

```bash
source ros/install/setup.bash
ros2 launch torque_aware_trajectory_ros certify_trajectory.launch.py \
  urdf:=$PWD/models/ur5/ur5.urdf limits_yaml:=$PWD/config/ur5_limits.yaml \
  inertia_yaml:=urdf end_effector_link:=tool0 \
  payload_kg:=3.0 payload_offset_m:="[0.0, 0.0, 0.05]"
```

Then, in another terminal, ask it to time a path. Joints are matched by
name, so their order in the message does not matter:

```bash
source ros/install/setup.bash
ros2 service call /certify_trajectory \
  torque_aware_trajectory_ros/srv/CertifyTrajectory "{trajectory: {
  joint_names: [elbow_joint, shoulder_lift_joint, shoulder_pan_joint,
                wrist_1_joint, wrist_2_joint, wrist_3_joint],
  points: [{positions: [1.8, -1.6, 0.0, -1.8, -1.57, 0.0]},
           {positions: [1.1, -1.0, 0.7, -1.5, -1.2, 0.5]},
           {positions: [0.4, -0.4, 1.4, -1.2, -0.8, 1.0]}]}}"
```

Before relying on the answer, check the limits it says it used:
`torque_limit_nm` in the response is one per name in `joint_names`, and
the node logs their source when it starts.

**In MoveIt,** the plugin takes the same settings as parameters, and the
URDF from `move_group`: see
[the wrapper's README](ros/torque_aware_trajectory_ros/README.md#the-adapter).
The planning group has to be the whole arm.

**From C++ directly,** the library refuses less, because it cannot know
what you left out:

```cpp
const auto limits = tat::Limits::fromYaml("my_arm_limits.yaml");
const tat::RobotModel arm("my_arm.urdf", limits,
                          {3.0, "tool0", {0.0, 0.0, 0.08}});
```

> **Set the payload's centre of mass yourself.** In `tat::Payload` it
> defaults to the origin of the link the payload is fixed to. The service
> and the plugin refuse a payload without one; the library does not, and
> certifies as if the load sat right at that origin. A load that is really
> further out usually needs more torque than that, so the answer can be a
> wrong pass.

**What was checked, and what was not.** The KUKA's dynamics were compared
with the PyBullet prototype's. The UR5's were compared with MuJoCo's
`mj_inverse`, in 500 random states empty and 500 with 3 kg: no joint's
torque differed by more than 4.0e-13 Nm.
[`tools/ur5_mujoco/compare.py`](tools/ur5_mujoco/compare.py) does that; it
is run by hand, not in CI. Both sides read the same URDF, so it checks the
calculation, not the masses and lengths in the file. The tests check the
UR5's torque by hand calculation in one pose, and its timings against its
limits. The acceleration limit of 60 rad/s^2 is the
prototype's setting, not a figure for your arm: set
`acceleration_limit_rad_s2` to what your controller accepts, among the
plugin's parameters or, for the service, in
[`config/torque_certification.yaml`](ros/torque_aware_trajectory_ros/config/torque_certification.yaml).
[docs/limits.md](docs/limits.md) applies to any arm.

## Documentation

* [Results inside MoveIt](docs/results.md): the three demo queries, the full torque curves, and the torque recheck.
* [Judged on torque and on speed](docs/torque_and_speed_results.md): both tables above per run, what changed from the previous version, and the 0.1 ms check.
* [Against TOTG with derated acceleration, judged on what the controller executes](docs/derating_controller_results.md): per-run tables, the tuning, the replan, the 0.1 ms check; and [its pre-registration](docs/derating_controller_preregistration.md). The first version, judged at the samples: [results](docs/derating_results.md) and [pre-registration](docs/derating_preregistration.md).
* [Torque between the waypoints, computation time, and the acceleration-by-payload grid](docs/followup_results.md): the check under the controller's interpolation, how the fix probes, where the plugin's fixed overhead comes from, and [the grid's pre-registration](docs/grid_preregistration.md).
* [Nine arms](docs/arm_survey.md): the core library on UR, Franka and KUKA arms, and their dynamics against MuJoCo's.
* [Architecture](docs/architecture.md): what the plugin replaces in a stock pipeline.
* [Alignment with the prototype](docs/alignment.md): the golden table, with the asserted tolerance and the measured worst case per row.
* [Obstacle distance: PyBullet's millimetre](docs/collision_margin.md): the collision margin, and what it means for the safety distance.
* [Five things that had to match](docs/alignment_pitfalls.md): the alignment traps, each found by measurement.
* [Where the numbers hold, and where they do not](docs/limits.md): inertia, friction, torque ratings, simulation only.
* [Reproducing it](docs/reproducing.md): the demo and the measurement, and what to do when the pinned packages move on.
* [The library](docs/library.md): layout, building, pinned versions, the tests, the classes, and speed.
* [Future work](docs/future_work.md): the collision check between samples, and the next steps after it.
* [Model provenance and licences](docs/provenance.md): where the arm model came from.
* [The demo package](ros/torque_aware_demo/README.md) and [the wrapper package](ros/torque_aware_trajectory_ros/README.md).

## Licence

The code, configuration and documentation written for this repository
are under the BSD 3-Clause licence; see [LICENSE](LICENSE). The files
under `models/` are third-party and keep their own licences;
see [docs/provenance.md](docs/provenance.md).
