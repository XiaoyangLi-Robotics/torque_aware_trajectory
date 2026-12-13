# Results: dense torque check, computation time, acceleration-by-payload grid

[Back to the README](../README.md)

These three measurements come from one pass per run over the 60
held-out test queries. The tool is `ros/torque_aware_demo/src/followup_experiments.cpp`;
its per-run CSVs and the full tables are in
`ros/torque_aware_demo/results/followup/`. The grid was pre-registered
in [grid_preregistration.md](grid_preregistration.md), committed on its
own (`9c52608`) before any code for it existed. There are five runs of
the same work, and every run planned 60 of 60 queries. Sections 1 and 3
use `run_1..5.csv`. Section 2 uses the Release-build runs, whose dense
and grid results also hold: the plugin is 0 over at 20 ms in every cell,
E1 to E3 hold, and the plugin is over under (b) at 7 kg on 49 to 53 of
60 per run, worst 1.311x to 1.498x.

## 1. Dense torque check, 60 rad/s^2

Each check samples the delivered trajectory every 1 ms, plus at every
waypoint. Two interpolations of the delivered waypoints were used:

* **(a) The library's own construction.** This is the construction
  `SplineTrajectory` uses: a cubic spline in time through the waypoint
  positions, with the end velocities prescribed
  (`CubicPath::clampedThrough`). It is applied here to the delivered
  waypoints, because those are all a consumer receives. It is **not**
  the plugin's internal trajectory before sampling, which this check
  does not see.
* **(b) What `joint_trajectory_controller` 4.43.1 runs.** This calls
  the controller's own `Trajectory::interpolate_between_points`, linked
  from the installed package. With position, velocity and acceleration
  on both waypoints, which both methods deliver, that function fits a
  **quintic** per segment. I checked this against the source at tag
  4.43.1: positions only gives linear, positions and velocities give
  cubic, and all three give quintic.

Each cell is the number of queries over the limit, out of the planned
test queries, followed by the worst multiple.

| run | method | payload | 20 ms samples | 1 ms, (a) | 1 ms, (b) |
| --- | --- | --- | --- | --- | --- |
| 1 | TOTG | 0 kg | 19 / 1.462x | 24 / 1.734x | 28 / 1.632x |
| 1 | TOTG | 7 kg | 60 / 3.733x | 60 / 4.400x | 60 / 4.718x |
| 1 | plugin | 0 kg | 0 / 0.9980x | 23 / 1.269x | 20 / 1.137x |
| 1 | plugin | 7 kg | 0 / 0.9992x | 59 / 1.399x | 51 / 1.408x |
| 2 | TOTG | 0 kg | 25 / 1.548x | 26 / 1.719x | 32 / 1.775x |
| 2 | TOTG | 7 kg | 60 / 4.606x | 60 / 4.419x | 60 / 4.996x |
| 2 | plugin | 0 kg | 0 / 0.9980x | 25 / 1.194x | 19 / 1.102x |
| 2 | plugin | 7 kg | 0 / 0.9996x | 59 / 1.401x | 52 / 1.415x |
| 3 | TOTG | 0 kg | 20 / 1.535x | 26 / 1.625x | 30 / 2.054x |
| 3 | TOTG | 7 kg | 60 / 3.973x | 60 / 4.562x | 60 / 5.339x |
| 3 | plugin | 0 kg | 0 / 0.9980x | 23 / 1.153x | 17 / 1.133x |
| 3 | plugin | 7 kg | 0 / 0.9990x | 59 / 1.361x | 55 / 1.368x |
| 4 | TOTG | 0 kg | 18 / 1.357x | 21 / 1.498x | 27 / 1.581x |
| 4 | TOTG | 7 kg | 60 / 4.298x | 60 / 4.691x | 60 / 5.031x |
| 4 | plugin | 0 kg | 0 / 0.9980x | 20 / 1.169x | 13 / 1.098x |
| 4 | plugin | 7 kg | 0 / 0.9990x | 57 / 1.268x | 52 / 1.359x |
| 5 | TOTG | 0 kg | 16 / 1.345x | 25 / 1.486x | 27 / 1.655x |
| 5 | TOTG | 7 kg | 59 / 3.796x | 59 / 4.249x | 59 / 4.646x |
| 5 | plugin | 0 kg | 0 / 0.9982x | 20 / 1.153x | 18 / 1.165x |
| 5 | plugin | 7 kg | 0 / 0.9991x | 58 / 1.366x | 52 / 1.487x |

**Under (b) the plugin is not at 0 over the limit.** At 7 kg it is over
on 51 to 55 of 60 per run, worst 1.359x to 1.487x. At 0 kg it is over
on 13 to 20 of 60, worst 1.098x to 1.165x. The plugin has not been
changed.

**Where it goes over, under (b), across the five runs:**

* **At 7 kg:** 262 trajectories were over.
  * The worst sample was on axis 2 in 169 of them, axis 4 in 51,
    axis 3 in 40 and axis 1 in 2.
  * The median excess was 9.7 %, the largest 48.7 %, on `single_box`
    trial 15, axis 3, at 0.269 s of 1.715 s. Its 20 ms check was
    0.9979x.
* **At 0 kg:** 87 trajectories were over.
  * The worst sample was on axis 2 in all of them.
  * The median excess was 5.5 %, the largest 16.5 %.
  * Most of the worst cases are at the very start, at t ≈ 0.03 s.
* **The mechanism.** It was traced on the three worst cases of a smoke
  run, from their waypoints.
  * The time-optimal profile switches between accelerating and not
    accelerating inside a single ~20 ms sample interval. In one case,
    on axis 2, the acceleration goes from 15.5 to 0.7 rad/s^2 across
    one interval.
  * The waypoints are mutually consistent. But the two endpoint
    accelerations do not describe the interval: the velocity change
    across it implies about 15.6 rad/s^2 on average.
  * A quintic forced to match all six boundary values overshoots to
    21 rad/s^2 in between, and the torque follows.
  * The acceleration change across the interval holding the worst
    sample has a median of 19.9 rad/s^2 at 7 kg and 43.0 at 0 kg. A few
    cases have a small change (minimum 0.8), so a switch inside the
    interval is the usual cause but not the only one.
* **The other interpolation.** Interpolation (a) puts the plugin over
  as often as (b), or more: 57 to 59 of 60 at 7 kg. A spline through
  the positions alone also has to bend between samples.

The 20 ms check, which the plugin enforces, says nothing about the
torque between samples. What a controller commands there depends on how
it interpolates the delivered waypoints. For
`joint_trajectory_controller`'s quintic, the gap is up to 49 %. TOTG
gets worse under the dense checks as well: up to 5.339x at 7 kg.

### Status of a fix

*As of 2026-12-13.* **Not fixed.** The plugin is unchanged, and so are
the numbers published for it, which are checks at its 20 ms waypoints.
The plan, in order:

1. **Cheap variants of the output**, each compared under (b) at 1 ms:
   * waypoints without accelerations, so the controller uses cubics;
   * waypoints at 5 ms and 2 ms;
   * a torque recheck that runs on the controller's interpolation at
     1 ms and slows the whole trajectory when it goes over.
2. **The default.** Make the plugin certify the motion the controller
   executes.
3. **Rerun the derating comparison** with every method checked under
   (b).

## 2. Computation time

This is the wall time of each `adapt()` call, the time parameterization
alone, with planning excluded. It was measured with
`std::chrono::steady_clock` around the call, on paths of the test set
at 60 rad/s^2. Each run has 60 calls per row. P95 is the nearest-rank
value.

**These five runs come from a Release build of every package**, run
separately into `results/followup/release_build/`. In the build behind
`run_1..5.csv`, the ROS packages had no build type. The core library,
which does the certification, was `-O3` there, since its CMakeLists
defaults to Release, but the plugin wrapper and the demo had no
optimization flags. MoveIt's TOTG comes from the apt packages, which
are optimized. The default-build timings are in `summary.md`, and they
are close to these: plugin medians 44.1 to 48.3 ms, TOTG 0.80 to
0.95 ms.

| run | method | median (ms) | P95 (ms) | max (ms) |
| --- | --- | --- | --- | --- |
| 1 | TOTG | 0.95 | 3.06 | 3.67 |
| 1 | plugin, 0 kg | 43.77 | 53.09 | 54.38 |
| 1 | plugin, 7 kg | 45.17 | 54.93 | 57.86 |
| 2 | TOTG | 0.91 | 3.05 | 5.41 |
| 2 | plugin, 0 kg | 48.98 | 54.28 | 57.92 |
| 2 | plugin, 7 kg | 50.17 | 55.61 | 56.87 |
| 3 | TOTG | 1.06 | 3.36 | 5.77 |
| 3 | plugin, 0 kg | 49.56 | 53.85 | 58.12 |
| 3 | plugin, 7 kg | 50.70 | 58.83 | 60.14 |
| 4 | TOTG | 0.89 | 2.49 | 3.27 |
| 4 | plugin, 0 kg | 47.63 | 54.63 | 56.66 |
| 4 | plugin, 7 kg | 49.27 | 55.66 | 57.22 |
| 5 | TOTG | 1.03 | 2.72 | 3.88 |
| 5 | plugin, 0 kg | 45.15 | 51.97 | 54.78 |
| 5 | plugin, 7 kg | 46.35 | 52.56 | 54.74 |

The plugin takes about 50 times as long as TOTG, and never more than
61 ms per trajectory in either build.

**Environment:**

* **Machine:** Intel Core Ultra 7 255H; WSL2 3.0.5.0, kernel
  6.18.58.1-microsoft-standard-WSL2, Ubuntu 24.04.5, 16 logical CPUs
  visible. It is a laptop with Windows running alongside, which is not
  a quiet benchmark machine.
* **Build:** the Release build for the table above. See the note before the table for the default build.
* **Threading:**
  * The calls run one after another on the process's main thread.
  * Neither the executable nor the plugin library links OpenMP or TBB,
    and the plugin's own code starts no threads.
  * The ROS middleware keeps its usual background threads in the same
    process, idle during the calls.
* **Not separated:** the first call of each run, with its cold caches,
  is included and not reported separately.

## 3. Acceleration limit by payload

Both methods were given `a` through the request's
`max_acceleration_scaling_factor = a / 60`. The derated TOTG is not in
the grid; the reason is in the pre-registration. "Over" means over at
the delivered 20 ms samples. Ratio is the median over the queries of
plugin duration divided by TOTG duration.

The per-run table, twelve cells × five runs, is in
`results/followup/summary.md`. Per cell, the median over the five runs:

| a (rad/s^2) | 0 kg | 2 kg | 7 kg |
| --- | --- | --- | --- |
| 10 | TOTG over 0, ratio 1.034 | TOTG over 0, ratio 1.034 | TOTG over 3, ratio 1.034 |
| 20 | TOTG over 0, ratio 1.038 | TOTG over 0, ratio 1.038 | TOTG over 30, ratio 1.051 |
| 40 | TOTG over 1, ratio 1.035 | TOTG over 22, ratio 1.037 | TOTG over 55, ratio 1.065 |
| 60 | TOTG over 19, ratio 1.037 | TOTG over 41, ratio 1.040 | TOTG over 60, ratio 1.083 |

The plugin was over the limit on 0 queries at 20 ms in all 60
cell-runs. TOTG's worst multiple ranges from 0.44x (10 rad/s^2, 0 kg)
to 4.61x (60 rad/s^2, 7 kg).

| expectation | decision rule (pre-registered) | verdict |
| --- | --- | --- |
| E1 | at 10 rad/s^2, ratio <= 1.05 at every payload in every run (observed 1.032 to 1.037) | **holds** |
| E2 | TOTG over-the-limit count, median over runs, never decreases with a or payload | **holds** |
| E3 | plugin ratio, median over runs, never decreases by more than 0.005 with a or payload | **holds** |

**Two observations, outside the decision rules:**

* **A floor of about 3.4 %.** The ratio stays at 1.032 to 1.041
  wherever TOTG is within the torque limits, at every acceleration
  unloaded. That part of the cost is not torque: it is a difference
  between the two methods even when torque never binds. Candidate
  causes are TOTG's 0.1 rad corner blending and the plugin's TOPP-RA
  discretization; I have not separated them. The torque cost on top of
  that floor is at most about 5 % (1.083 against 1.034).
* **E3 holds only within its tolerance.** At 0 kg the ratio dips from
  1.038 to 1.035 between 20 and 40 rad/s^2. That is within the
  pre-registered 0.005, so it does not count against E3.

## Deviations and fixes found while building this

These were found in smoke runs, before the five recorded runs:

* **Nanosecond rounding.** The first harness chose the controller's
  segment in seconds but stamped times in nanoseconds. Rounding could
  put a sample 1 ns past a segment's end, where the controller's
  function falls back to linear interpolation with zero acceleration.
  The fix was to choose the segment in integer nanoseconds.
* **Waypoints off the 1 ms grid.** The plugin's sample period is the
  duration divided evenly, a little under 20 ms, so its waypoints fall
  between 1 ms ticks. The 1 ms grid now includes every waypoint's own
  time. After both fixes, the 1 ms check under (b) is never below the
  20 ms check, as it must not be.
* **Optional target.** `followup_experiments` is built only where
  `joint_trajectory_controller` is installed. The CI image does not
  carry it, and CI builds without it.
