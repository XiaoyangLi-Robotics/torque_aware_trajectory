# torque_aware_trajectory

[![CI](https://github.com/XiaoyangLi-Robotics/torque_aware_trajectory/actions/workflows/ci.yml/badge.svg)](https://github.com/XiaoyangLi-Robotics/torque_aware_trajectory/actions/workflows/ci.yml)

**MoveIt 2 plans a path that avoids obstacles. This plugin times it so that
the motors are not asked for more than they can give, with the payload on.**
Every joint stays within its published torque and speed limits, by the arm's
dynamic model, and a path no timing can save is refused. A C++17 core without ROS, wrapped as a MoveIt 2
plugin and a ROS 2 service.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="ros/torque_aware_demo/results/headline_large_box_7kg_dark.png">
  <img alt="Highest axis torque as a percentage of its limit, against time, on one path at 7 kg, as joint_trajectory_controller executes it: MoveIt TOTG peaks at 201 % and finishes in 1.21 s; this plugin peaks at 94.5 % and finishes in 1.36 s." src="ros/torque_aware_demo/results/headline_large_box_7kg_light.png">
</picture>

*One planned path, KUKA iiwa 7 with 7 kg. MoveIt's default timing asks a
joint for twice its torque limit; this plugin stays under it and arrives
0.16 s later. The query was
[picked by rule, not by eye](docs/measurements.md#torque-on-one-path-at-7-kg).*

## Results

Sixty held-out paths at 7 kg in MoveIt, five runs, all in simulation. Each
timing is judged on the motion `joint_trajectory_controller` would execute
from it, every 1 ms, with no tolerance:

| method | over a torque limit | over a speed limit | duration / TOTG |
| --- | --- | --- | --- |
| MoveIt default (TOTG) | 59 to 60 of 60 | 59 to 60 of 60 | 1 |
| TOTG, slowed down globally | 0 of 60 | 51 to 57 of 60 | 1.557 to 1.640 |
| TOTG, slowed down per axis | 1 to 4 of 60 | 53 to 57 of 60 | 1.351 to 1.419 |
| **this plugin** | **0 of 60** | **0 of 60** | 1.112 to 1.150 |

* **About 30 % less time than slowing everything down:** global derating also
  holds torque, at 1.557 to 1.640 times TOTG's duration. Its speed excess is
  at most 0.33 %, so what it really costs is time. Both deratings were tuned
  on sixty other paths.
* **Checked between the waypoints too.** An earlier version was over on 51 to
  55 of 60 there;
  [how that was found and fixed](docs/measurements.md#fixed-torque-and-speed-between-the-waypoints).
* **Not run on a real robot yet,** and friction is not modelled:
  [where the numbers hold, and where they do not](docs/limits.md).

Every run and how it was measured: [docs/measurements.md](docs/measurements.md).

## Nine arms

The core library, outside MoveIt, on 60 random joint paths per arm at its
rated payload. Not a comparison between arms:

| arm | payload | torque left out, over at 60 rad/s^2 | at 10 rad/s^2 | torque-aware, over torque or speed |
| --- | --- | --- | --- | --- |
| UR3e | 3 kg | 53 of 60, up to 3.06x | 3 of 60, up to 1.16x | **0 of 60** |
| UR5 (CB3) | 5 kg | 51 of 60, up to 4.92x | 7 of 60, up to 1.23x | **0 of 60** |
| UR5e | 5 kg | 54 of 60, up to 5.42x | 12 of 60, up to 1.34x | **0 of 60** |
| UR10e | 12.5 kg | 60 of 60, up to 9.25x | 40 of 60, up to 2.40x | **0 of 60** |
| UR16e | 16 kg | 59 of 60, up to 5.55x | 20 of 60, up to 1.68x | **0 of 60** |
| Franka FER (Panda) | 3 kg | 57 of 60, up to 4.22x | 9 of 60, up to 1.35x | **0 of 60** |
| Franka FR3 | 3 kg | 60 of 60, up to 4.65x | 21 of 60, up to 1.56x | **0 of 60** |
| KUKA iiwa 7 R800 | 7 kg | 60 of 60, up to 4.91x | 15 of 60, up to 1.30x | **0 of 60** |
| KUKA iiwa 14 R820 | 14 kg | 60 of 60, up to 4.87x | 10 of 60, up to 1.42x | **0 of 60** |

On all nine, torque agrees with MuJoCo's to 2.7e-12 Nm. The rules, which were
written before the run, and every table:
[docs/arm_survey.md](docs/arm_survey.md).

## How it works

1. **Time it:** TOPP-RA finds the fastest timing within velocity,
   acceleration and torque limits, with the payload in the dynamics.
2. **Check what will really run:** the controller's own interpolation between
   the waypoints, every 0.1 ms.
3. **Slow down only as needed:** stretching time by s scales the motion's part
   of the torque by 1/s^2 and leaves gravity's, tau(s) = g + (tau - g) / s^2,
   so the factor can be solved for. If gravity alone is too much, it refuses.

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

It takes any serial arm of revolute joints with a range. Describe four things,
and anything left out is refused, not filled in: a URDF with real inertias, a
file of published torque and velocity limits, where the inertias come from,
and the payload. [A worked UR5 example](docs/your_robot.md).

## The demo

![the demo running](ros/torque_aware_demo/results/rviz_demo.gif)

*MoveIt and RViz with mock hardware. Recorded on 12 December 2026, before the
plugin held torque and speed to their limits between the waypoints as well. It
is here only to show the workflow; for the numbers, go by the tables above.*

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

## Documentation

* [The numbers on this page, in full](docs/measurements.md): every run, how the query was picked, what changed between versions, and the fix between the waypoints.
* [Use it with your robot](docs/your_robot.md): what to describe, a worked UR5 example, C++, and sending your own trajectory.
* [Results inside MoveIt](docs/results.md): the three demo queries, the full torque curves, and the torque recheck.
* [Judged on torque and on speed](docs/torque_and_speed_results.md): both results tables per run, what changed from the previous version, and the 0.1 ms check.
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
