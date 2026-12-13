# Pre-registration: acceleration limit by payload

[Back to the README](../README.md)

Written on 2026-12-13, against commit `3979957`, before any code for this
grid exists and before it has been run. Committed on its own and not
edited afterwards; results and any deviation go in a separate file.

## What is known when this is written

Only the grid's corner at 60 rad/s^2, 0 and 7 kg, from
[derating_results.md](derating_results.md): on the test set, TOTG is
over the torque limit on 60 of 60 at 7 kg and on 12 to 22 at 0 kg; the
plugin is over on none, at a median 1.074 to 1.088 times TOTG's
duration at 7 kg and 1.029 to 1.038 at 0 kg. Nothing has been run at
10, 20 or 40 rad/s^2 or at 2 kg.

## The grid

* acceleration limit `a` in {10, 20, 40, 60} rad/s^2, by payload in
  {0, 2, 7} kg: twelve cells;
* the 60 held-out test queries (`config/test_queries.yaml`), each
  planned once per run exactly as in the derated comparison, and that
  one path timed in every cell;
* both methods are given the limit the same way: the request's
  `max_acceleration_scaling_factor = a / 60`, velocity scaling 1. TOTG
  scales its 60 rad/s^2 joint limit by it; the plugin scales its
  kinematic acceleration limit by it and never its torque limits;
* TOTG's timing does not depend on the payload, only the judgement of
  it does; the plugin is retimed at each payload;
* "over the limit" and "worst" as in [results.md](results.md): the
  delivered 20 ms samples, published torque limits, tolerance 0;
* duration ratio: the median, over the planned queries, of the
  plugin's duration divided by TOTG's on the same path;
* five runs, OMPL seed 20261212, every cell listed per run.

**The derated TOTG is not in the grid.** Its factors were fitted on the
tuning set at 60 rad/s^2 and 7 kg. At any other acceleration limit or
payload the same factor is a different absolute acceleration, fitted to
nothing; refitting it in every cell would be twelve new tuning runs,
which is a different experiment. That a derating holds only at the
operating point it was tuned for is the weakness the earlier comparison
measured; it is not re-measured here.

## The expectations

As given:

> 加速度低时力矩约束很少起作用，本插件的时长应该接近 TOTG；加速度越高、负载越大，TOTG 超限越多，本插件的时长代价也越大。

And how each part is decided, fixed here:

* **E1, low acceleration, the plugin is close to TOTG.** At
  `a = 10`, for each of the three payloads, the duration ratio is at
  most **1.05** in every one of the five runs.
* **E2, TOTG goes over more as acceleration and payload grow.** Take,
  per cell, the median over the five runs of the number of test queries
  TOTG is over the limit on. That number never decreases along
  10 -> 20 -> 40 -> 60 at any payload, and never decreases along
  0 -> 2 -> 7 kg at any acceleration.
* **E3, the plugin's time cost grows with acceleration and payload.**
  Take, per cell, the median over the five runs of the duration ratio.
  It never decreases by more than **0.005** along the same two
  directions.

Each holds only if every comparison it names holds; a failure is
reported with the cells where it failed. The plugin is also expected to
be over the limit on 0 test queries in every cell of every run; that is
reported, not stated as one of the three.

## Measured in the same runs, with no expectation attached

* **Dense torque check**, at 60 rad/s^2, 0 and 7 kg, for both methods'
  delivered trajectories: torque evaluated every 1 ms, under two
  interpolations of the delivered waypoints: (a) the library's own
  construction, the one `SplineTrajectory` uses, a cubic spline in time
  through the waypoint positions with the end velocities prescribed
  (`CubicPath::clampedThrough`); (b) what `joint_trajectory_controller`
  4.43.1 does with waypoints that carry position, velocity and
  acceleration, a quintic per segment, by calling its own
  `Trajectory::interpolate_between_points`. Over-the-limit counts and
  worst multiples under the 20 ms and the 1 ms checks; if the plugin is
  over under (b), where and by how much, with no change to the plugin.
* **Computation time** of each `adapt()` call, the time
  parameterization alone with planning excluded, for the plugin and
  for TOTG at 60 rad/s^2: median, 95th percentile and maximum, with the
  machine, the operating system and the threading stated.
