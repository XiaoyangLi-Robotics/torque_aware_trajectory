# torque_aware_trajectory

[![CI](https://github.com/m18121435968-collab/torque_aware_trajectory/actions/workflows/ci.yml/badge.svg)](https://github.com/m18121435968-collab/torque_aware_trajectory/actions/workflows/ci.yml)

A MoveIt 2 time-parameterization plugin, on a ROS-free C++17 core,
that times a planned path so no axis of a 7-axis arm is asked for more
torque than it can deliver, under payload.

![the demo running](ros/torque_aware_demo/results/rviz_demo.gif)

## Torque on one path, at 7 kg

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="ros/torque_aware_demo/results/headline_large_box_7kg_dark.png">
  <img alt="Highest axis torque as a percentage of its limit, against time, on one path at 7 kg: MoveIt TOTG peaks at 141 % and finishes in 1.33 s; this plugin peaks at 96 % and finishes in 1.43 s." src="ros/torque_aware_demo/results/headline_large_box_7kg_light.png">
</picture>

On the same planned path, MoveIt's TOTG asks one axis for 141 % of its
torque limit; this plugin stays under 100 % and arrives 0.10 s later.

The query was picked by rule, not by eye: `large_box` trial 4. In each
scene the rule takes the recorded query whose 7 kg duration difference
between the two methods is closest to that scene's median. Of the three
scenes' picks, this one's difference, 0.103 s, is the median of the
three. Each curve is the highest of the seven axes' utilizations at each
sample. [docs/results.md](docs/results.md#full-torque-curves) has every
axis, unloaded and at 7 kg, for all three scenes.

## Results

The same sixty OMPL paths were timed both ways, from identical
velocity, acceleration and torque limits, at a 7 kg payload. The sweep
was run five times:

| run | TOTG over the limit | TOTG worst | ours over the limit | ours worst | median ours / TOTG duration |
| --- | --- | --- | --- | --- | --- |
| 1 | 58 of 60 | 4.115x | 0 of 60 | 0.9998x | 1.099 |
| 2 | 58 of 60 | 4.115x | 0 of 60 | 0.9992x | 1.086 |
| 3 | 58 of 60 | 4.377x | 0 of 60 | 0.9992x | 1.089 |
| 4 | 58 of 60 | 4.215x | 0 of 60 | 0.9992x | 1.097 |
| 5 | 57 of 60 | 4.932x | 0 of 60 | 0.9996x | 1.077 |

"Worst" is the highest required torque found, as a multiple of that
axis's limit.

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

## Documentation

* [Results inside MoveIt](docs/results.md): the three demo queries, the full torque curves, and the torque recheck.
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
under `models/kuka_iiwa/` are third-party and keep their own licences;
see [docs/provenance.md](docs/provenance.md).
