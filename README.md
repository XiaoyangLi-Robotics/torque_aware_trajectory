# torque_aware_trajectory

A MoveIt 2 time-parameterization plugin, on a ROS-free C++17 core,
that times a planned path so no axis of a 7-axis arm is asked for more
torque than it can deliver, under payload.

![the demo running](ros/torque_aware_demo/results/rviz_demo.gif)

The same sixty OMPL paths were timed both ways from identical velocity,
acceleration and torque limits, at a 7 kg payload. The sweep was run
five times, so the table counts 300 paths:

| time parameterization | over the torque limit | worst required torque | duration |
| --- | --- | --- | --- |
| MoveIt's stock TOTG | **289 of 300** | **4.932x** the limit | baseline |
| this plugin | **0 of 300** | 0.9998x the limit | median 1.077 to 1.099x TOTG, per run |

Every test, the golden alignment against the original PyBullet
prototype included, in one command:

```bash
docker build -t torque-aware-trajectory . && docker run --rm torque-aware-trajectory
```

## Documentation

* [Results inside MoveIt](docs/results.md): the per-run table, the three demo queries, and the torque recheck.
* [Architecture](docs/architecture.md): the diagram, and what the plugin replaces in a stock pipeline.
* [Alignment with the prototype](docs/alignment.md): the golden table, with the asserted tolerance and the measured worst case per row.
* [Obstacle distance: PyBullet's millimetre](docs/collision_margin.md): the collision margin, and what it means for the safety distance.
* [Five things that had to match](docs/alignment_pitfalls.md): the alignment traps, each found by measurement.
* [Where the numbers hold, and where they do not](docs/limits.md): inertia, friction, torque ratings, simulation only.
* [Reproducing it](docs/reproducing.md): Docker, a native build with the GUI demo, and what to do when the pinned packages move on.
* [The library](docs/library.md): layout, building, pinned versions, the tests, the classes, and speed.
* [Future work](docs/future_work.md): the collision check between samples, and the next steps after it.
* [Model provenance and licences](docs/provenance.md): where the arm model came from.
* [The demo package](ros/torque_aware_demo/README.md) and [the wrapper package](ros/torque_aware_trajectory_ros/README.md).

## Licence

The code, configuration and documentation written for this repository
are under the BSD 3-Clause licence; see [LICENSE](LICENSE). The files
under `models/kuka_iiwa/` are third-party and keep their own licences;
see [docs/provenance.md](docs/provenance.md).
