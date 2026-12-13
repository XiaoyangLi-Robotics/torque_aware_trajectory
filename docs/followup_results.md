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

*As of 2026-12-13.*

* **Done (step 2):** by default, the plugin now certifies the motion
  `joint_trajectory_controller` executes from its waypoints, and not
  just the waypoints. See
  [section 5](#5-the-plugin-certifies-what-the-controller-executes).
  End to end, on the test set, it is over the limit on 0 queries
  under the controller's interpolation at both payloads.
* **Done (step 3):** the derating comparison, rerun with every method
  checked under (b) and the factors tuned again under it: H1 to H3
  hold. See [derating_controller_results.md](derating_controller_results.md).
* **Done (step 4):** where the floor in section 3 comes from. See
  [section 6](#6-where-the-floor-comes-from).
* **Unchanged:** the tables above in sections 1 to 3 come from the
  plugin before that change. The README now shows numbers under (b).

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
  [Section 6](#6-where-the-floor-comes-from) splits it: about 2 points
  are the rescaling loop and about 1 is TOPP-RA's own answer.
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

## 4. Diagnosis: which output the controller can follow

This is step 1 of the fix. Each variant of the plugin's output is
judged the same way:

* through `joint_trajectory_controller`'s own
  `interpolate_between_points`;
* every 1 ms, and at both ends of every segment, so that a cubic's jump
  in acceleration at a waypoint is seen from both sides;
* also every 0.1 ms, which turned out to matter.

The tool is `src/interpolation_diagnosis.cpp`, run through
`followup.launch.py tool:=interpolation_diagnosis`. Data are in
`results/interpolation/`. There were five runs on a Release build;
each planned 60 of 60 test queries.

**Variants**, all combinations of:

* **Sample period:** 20 ms (the current output), 5 ms or 2 ms.
* **Waypoints with or without accelerations.** Without them, the
  controller fits a cubic instead of a quintic.
* **No recheck, or a recheck at a 1 ms or 0.1 ms step.** The recheck
  runs on the controller's interpolation. When an axis is over, it
  stretches the whole trajectory: times times s, velocities over s,
  accelerations over s^2, on the same waypoints. s comes from
  tau(s) = g + (tau - g) / s^2, with the library's own 1.001 margin and
  at most 8 passes.

"Current" is the 20 ms quintic output with no recheck. Every ratio is
a median or mean, over the queries, of a variant's duration divided by
that query's current duration. The plugin was called through
`Certification::fromPath`; its durations equal the adapter's to 0 s on
all 600 trajectories checked.

**Does the relation hold under this stretching?** Analytically, yes.
The quintic or cubic through the stretched end values is the old one
with time stretched, because the interpolant is unique given its end
values. So velocity divides by s and acceleration by s^2 everywhere in
between. The dynamics have no friction term, dry friction being zero
as in the prototype, so torque minus gravity divides by s^2.

Numerically, I compared it at a stretch of 1.25, on every query at
7 kg, on about 67,000 to 72,000 probes per run. The largest error was
3.2e-4 Nm, or 1.8e-6 of a limit, for both interpolations. I take that
to be the rounding of stamps to nanoseconds; that is 未核实.

Over the five runs, the range across runs:

| payload | variant | over at 1 ms | worst at 1 ms | over / worst at 0.1 ms | at its waypoints | median / current | mean / current | max / current | median / TOTG |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 0 kg | 20 ms, quintic | 18 of 60 | 1.0935x | 18 / 1.0935x | 0.9981x | 1.000 | 1.000 | 1.000 | 1.033 |
| 1 | 0 kg | 5 ms, quintic | 11 of 60 | 1.1334x | 14 / 1.1349x | 0.9992x | 1.000 | 1.001 | 1.024 | 1.034 |
| 1 | 0 kg | 2 ms, quintic | 7 of 60 | 1.0534x | 14 / 1.0887x | 0.9980x | 1.000 | 1.003 | 1.034 | 1.040 |
| 1 | 0 kg | 20 ms, cubic | 28 of 60 | 1.2911x | 28 / 1.2911x | 0.9981x | 1.000 | 1.000 | 1.000 | 1.033 |
| 1 | 0 kg | 5 ms, cubic | 23 of 60 | 1.2410x | 23 / 1.2410x | 0.9992x | 1.000 | 1.001 | 1.024 | 1.034 |
| 1 | 0 kg | 2 ms, cubic | 23 of 60 | 1.2510x | 23 / 1.2510x | 0.9980x | 1.000 | 1.003 | 1.034 | 1.040 |
| 1 | 0 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 0.9999x | 3 / 1.0008x | 0.9613x | 1.000 | 1.008 | 1.056 | 1.048 |
| 1 | 0 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9992x | 7 / 1.0188x | 0.9992x | 1.000 | 1.006 | 1.070 | 1.045 |
| 1 | 0 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9991x | 12 / 1.0237x | 0.9833x | 1.000 | 1.005 | 1.053 | 1.046 |
| 1 | 0 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9490x | 1.000 | 1.038 | 1.146 | 1.065 |
| 1 | 0 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9985x | 0 / 0.9985x | 0.9992x | 1.000 | 1.030 | 1.133 | 1.055 |
| 1 | 0 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9833x | 1.000 | 1.028 | 1.141 | 1.056 |
| 1 | 0 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9613x | 1.000 | 1.008 | 1.056 | 1.048 |
| 1 | 0 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9992x | 0 / 0.9992x | 0.9992x | 1.000 | 1.007 | 1.071 | 1.045 |
| 1 | 0 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9980x | 0 / 0.9988x | 0.9833x | 1.000 | 1.007 | 1.053 | 1.048 |
| 1 | 0 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9490x | 1.000 | 1.038 | 1.146 | 1.065 |
| 1 | 0 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9985x | 0 / 0.9985x | 0.9992x | 1.000 | 1.030 | 1.133 | 1.055 |
| 1 | 0 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9833x | 1.000 | 1.028 | 1.141 | 1.056 |
| 1 | 7 kg | 20 ms, quintic | 53 of 60 | 1.3621x | 53 / 1.3625x | 0.9990x | 1.000 | 1.000 | 1.000 | 1.078 |
| 1 | 7 kg | 5 ms, quintic | 54 of 60 | 1.1988x | 55 / 1.2432x | 0.9988x | 1.000 | 1.000 | 1.033 | 1.083 |
| 1 | 7 kg | 2 ms, quintic | 34 of 60 | 1.1325x | 49 / 1.1866x | 0.9996x | 1.000 | 1.010 | 1.058 | 1.090 |
| 1 | 7 kg | 20 ms, cubic | 53 of 60 | 1.6616x | 53 / 1.6616x | 0.9990x | 1.000 | 1.000 | 1.000 | 1.078 |
| 1 | 7 kg | 5 ms, cubic | 57 of 60 | 1.5050x | 57 / 1.5050x | 0.9988x | 1.000 | 1.000 | 1.033 | 1.083 |
| 1 | 7 kg | 2 ms, cubic | 58 of 60 | 1.5650x | 58 / 1.5650x | 0.9996x | 1.000 | 1.010 | 1.058 | 1.090 |
| 1 | 7 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 0.9999x | 8 / 1.0018x | 0.9979x | 1.048 | 1.057 | 1.169 | 1.148 |
| 1 | 7 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9998x | 27 / 1.0155x | 0.9981x | 1.048 | 1.042 | 1.095 | 1.130 |
| 1 | 7 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9996x | 37 / 1.1157x | 0.9991x | 1.029 | 1.028 | 1.168 | 1.107 |
| 1 | 7 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.123 | 1.114 | 1.338 | 1.209 |
| 1 | 7 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9981x | 1.126 | 1.113 | 1.294 | 1.217 |
| 1 | 7 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9975x | 1.123 | 1.118 | 1.412 | 1.208 |
| 1 | 7 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9989x | 0 / 0.9990x | 0.9979x | 1.049 | 1.058 | 1.170 | 1.148 |
| 1 | 7 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9989x | 0 / 0.9993x | 0.9981x | 1.049 | 1.044 | 1.096 | 1.131 |
| 1 | 7 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9991x | 0 / 1.0000x | 0.9975x | 1.038 | 1.037 | 1.171 | 1.120 |
| 1 | 7 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.123 | 1.114 | 1.338 | 1.209 |
| 1 | 7 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9981x | 1.126 | 1.113 | 1.294 | 1.217 |
| 1 | 7 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9975x | 1.123 | 1.118 | 1.412 | 1.208 |
| 2 | 0 kg | 20 ms, quintic | 22 of 60 | 1.2405x | 22 / 1.2433x | 0.9980x | 1.000 | 1.000 | 1.000 | 1.033 |
| 2 | 0 kg | 5 ms, quintic | 15 of 60 | 1.1030x | 16 / 1.1114x | 0.9994x | 1.000 | 1.001 | 1.025 | 1.036 |
| 2 | 0 kg | 2 ms, quintic | 6 of 60 | 1.0406x | 17 / 1.0929x | 0.9990x | 1.000 | 1.002 | 1.039 | 1.040 |
| 2 | 0 kg | 20 ms, cubic | 28 of 60 | 1.2697x | 28 / 1.2697x | 0.9980x | 1.000 | 1.000 | 1.000 | 1.033 |
| 2 | 0 kg | 5 ms, cubic | 21 of 60 | 1.3196x | 21 / 1.3196x | 0.9994x | 1.000 | 1.001 | 1.025 | 1.036 |
| 2 | 0 kg | 2 ms, cubic | 26 of 60 | 1.2857x | 26 / 1.2857x | 0.9990x | 1.000 | 1.002 | 1.039 | 1.040 |
| 2 | 0 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 0.9997x | 2 / 1.0005x | 0.9577x | 1.000 | 1.013 | 1.137 | 1.048 |
| 2 | 0 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9997x | 5 / 1.0392x | 0.9994x | 1.000 | 1.011 | 1.065 | 1.043 |
| 2 | 0 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9992x | 15 / 1.0521x | 0.9879x | 1.000 | 1.004 | 1.048 | 1.043 |
| 2 | 0 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9673x | 1.000 | 1.045 | 1.151 | 1.064 |
| 2 | 0 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9991x | 0 / 0.9991x | 0.9994x | 1.000 | 1.029 | 1.149 | 1.049 |
| 2 | 0 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9834x | 1.000 | 1.037 | 1.152 | 1.060 |
| 2 | 0 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9989x | 0.9577x | 1.000 | 1.013 | 1.137 | 1.048 |
| 2 | 0 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9994x | 1.000 | 1.012 | 1.065 | 1.043 |
| 2 | 0 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9981x | 0 / 0.9991x | 0.9879x | 1.000 | 1.008 | 1.056 | 1.045 |
| 2 | 0 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9673x | 1.000 | 1.045 | 1.151 | 1.064 |
| 2 | 0 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9991x | 0 / 0.9991x | 0.9994x | 1.000 | 1.029 | 1.149 | 1.049 |
| 2 | 0 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9834x | 1.000 | 1.037 | 1.152 | 1.060 |
| 2 | 7 kg | 20 ms, quintic | 51 of 60 | 1.4408x | 51 / 1.4446x | 0.9996x | 1.000 | 1.000 | 1.000 | 1.078 |
| 2 | 7 kg | 5 ms, quintic | 54 of 60 | 1.2031x | 56 / 1.2454x | 0.9997x | 1.000 | 1.001 | 1.030 | 1.079 |
| 2 | 7 kg | 2 ms, quintic | 32 of 60 | 1.0857x | 47 / 1.1182x | 0.9999x | 1.000 | 1.009 | 1.052 | 1.091 |
| 2 | 7 kg | 20 ms, cubic | 52 of 60 | 1.4762x | 52 / 1.4762x | 0.9996x | 1.000 | 1.000 | 1.000 | 1.078 |
| 2 | 7 kg | 5 ms, cubic | 58 of 60 | 1.3746x | 58 / 1.3746x | 0.9997x | 1.000 | 1.001 | 1.030 | 1.079 |
| 2 | 7 kg | 2 ms, cubic | 57 of 60 | 1.3980x | 57 / 1.3980x | 0.9999x | 1.000 | 1.009 | 1.052 | 1.091 |
| 2 | 7 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 1.0000x | 5 / 1.0011x | 0.9979x | 1.048 | 1.054 | 1.313 | 1.150 |
| 2 | 7 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9999x | 29 / 1.0219x | 0.9980x | 1.043 | 1.037 | 1.095 | 1.122 |
| 2 | 7 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9996x | 31 / 1.0760x | 0.9977x | 1.023 | 1.023 | 1.059 | 1.103 |
| 2 | 7 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.113 | 1.109 | 1.310 | 1.206 |
| 2 | 7 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9980x | 1.117 | 1.108 | 1.271 | 1.204 |
| 2 | 7 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9997x | 0 / 0.9997x | 0.9980x | 1.111 | 1.100 | 1.154 | 1.191 |
| 2 | 7 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9988x | 0 / 0.9991x | 0.9979x | 1.048 | 1.054 | 1.316 | 1.150 |
| 2 | 7 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9991x | 0 / 0.9995x | 0.9980x | 1.045 | 1.040 | 1.096 | 1.126 |
| 2 | 7 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9995x | 0 / 0.9999x | 0.9839x | 1.032 | 1.030 | 1.059 | 1.119 |
| 2 | 7 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.113 | 1.109 | 1.310 | 1.206 |
| 2 | 7 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9980x | 1.117 | 1.108 | 1.271 | 1.204 |
| 2 | 7 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9997x | 0 / 0.9997x | 0.9980x | 1.111 | 1.100 | 1.154 | 1.191 |
| 3 | 0 kg | 20 ms, quintic | 17 of 60 | 1.1801x | 17 / 1.1804x | 0.9980x | 1.000 | 1.000 | 1.000 | 1.035 |
| 3 | 0 kg | 5 ms, quintic | 13 of 60 | 1.1533x | 13 / 1.2190x | 0.9920x | 1.000 | 1.002 | 1.033 | 1.036 |
| 3 | 0 kg | 2 ms, quintic | 8 of 60 | 1.0774x | 10 / 1.1815x | 0.9980x | 1.000 | 1.002 | 1.033 | 1.038 |
| 3 | 0 kg | 20 ms, cubic | 24 of 60 | 1.3771x | 24 / 1.3771x | 0.9980x | 1.000 | 1.000 | 1.000 | 1.035 |
| 3 | 0 kg | 5 ms, cubic | 21 of 60 | 1.5985x | 21 / 1.5985x | 0.9920x | 1.000 | 1.002 | 1.033 | 1.036 |
| 3 | 0 kg | 2 ms, cubic | 21 of 60 | 1.5585x | 21 / 1.5585x | 0.9980x | 1.000 | 1.002 | 1.033 | 1.038 |
| 3 | 0 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 0.9997x | 1 / 1.0005x | 0.9719x | 1.000 | 1.009 | 1.080 | 1.049 |
| 3 | 0 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9997x | 8 / 1.0153x | 0.9846x | 1.000 | 1.010 | 1.120 | 1.042 |
| 3 | 0 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9989x | 7 / 1.0701x | 0.9904x | 1.000 | 1.005 | 1.053 | 1.043 |
| 3 | 0 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9580x | 1.000 | 1.036 | 1.160 | 1.058 |
| 3 | 0 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9653x | 1.000 | 1.031 | 1.312 | 1.060 |
| 3 | 0 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9834x | 1.000 | 1.031 | 1.219 | 1.054 |
| 3 | 0 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9711x | 1.000 | 1.009 | 1.080 | 1.049 |
| 3 | 0 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9984x | 0 / 0.9986x | 0.9795x | 1.000 | 1.010 | 1.126 | 1.042 |
| 3 | 0 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9981x | 0 / 0.9998x | 0.9834x | 1.000 | 1.007 | 1.078 | 1.048 |
| 3 | 0 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9580x | 1.000 | 1.036 | 1.160 | 1.058 |
| 3 | 0 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9653x | 1.000 | 1.031 | 1.312 | 1.060 |
| 3 | 0 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9834x | 1.000 | 1.031 | 1.219 | 1.054 |
| 3 | 7 kg | 20 ms, quintic | 50 of 60 | 1.3109x | 50 / 1.3125x | 0.9992x | 1.000 | 1.000 | 1.000 | 1.080 |
| 3 | 7 kg | 5 ms, quintic | 50 of 60 | 1.2002x | 50 / 1.2414x | 0.9990x | 1.000 | 1.002 | 1.062 | 1.085 |
| 3 | 7 kg | 2 ms, quintic | 32 of 60 | 1.1089x | 47 / 1.1518x | 0.9995x | 1.000 | 1.008 | 1.081 | 1.089 |
| 3 | 7 kg | 20 ms, cubic | 54 of 60 | 1.6432x | 54 / 1.6432x | 0.9992x | 1.000 | 1.000 | 1.000 | 1.080 |
| 3 | 7 kg | 5 ms, cubic | 58 of 60 | 1.6349x | 58 / 1.6349x | 0.9990x | 1.000 | 1.002 | 1.062 | 1.085 |
| 3 | 7 kg | 2 ms, cubic | 58 of 60 | 1.4020x | 58 / 1.4020x | 0.9995x | 1.000 | 1.008 | 1.081 | 1.089 |
| 3 | 7 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 0.9998x | 3 / 1.0024x | 0.9979x | 1.033 | 1.042 | 1.195 | 1.125 |
| 3 | 7 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9996x | 28 / 1.0216x | 0.9981x | 1.043 | 1.042 | 1.171 | 1.125 |
| 3 | 7 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9998x | 37 / 1.0808x | 0.9950x | 1.020 | 1.023 | 1.081 | 1.109 |
| 3 | 7 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.110 | 1.111 | 1.446 | 1.196 |
| 3 | 7 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9981x | 1.124 | 1.117 | 1.443 | 1.213 |
| 3 | 7 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9968x | 1.116 | 1.105 | 1.331 | 1.192 |
| 3 | 7 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9989x | 0 / 0.9992x | 0.9979x | 1.033 | 1.043 | 1.195 | 1.126 |
| 3 | 7 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9987x | 0 / 0.9994x | 0.9981x | 1.045 | 1.044 | 1.176 | 1.126 |
| 3 | 7 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9998x | 0 / 1.0000x | 0.9878x | 1.033 | 1.031 | 1.083 | 1.110 |
| 3 | 7 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.110 | 1.111 | 1.446 | 1.196 |
| 3 | 7 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9981x | 1.124 | 1.117 | 1.443 | 1.213 |
| 3 | 7 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9968x | 1.116 | 1.105 | 1.331 | 1.192 |
| 4 | 0 kg | 20 ms, quintic | 22 of 60 | 1.1978x | 22 / 1.1982x | 0.9992x | 1.000 | 1.000 | 1.000 | 1.033 |
| 4 | 0 kg | 5 ms, quintic | 15 of 60 | 1.1492x | 17 / 1.1634x | 0.9997x | 1.000 | 1.001 | 1.025 | 1.036 |
| 4 | 0 kg | 2 ms, quintic | 5 of 60 | 1.0525x | 12 / 1.0888x | 0.9980x | 1.000 | 1.002 | 1.033 | 1.041 |
| 4 | 0 kg | 20 ms, cubic | 28 of 60 | 1.2929x | 28 / 1.2929x | 0.9992x | 1.000 | 1.000 | 1.000 | 1.033 |
| 4 | 0 kg | 5 ms, cubic | 23 of 60 | 1.2816x | 23 / 1.2816x | 0.9997x | 1.000 | 1.001 | 1.025 | 1.036 |
| 4 | 0 kg | 2 ms, cubic | 22 of 60 | 1.2787x | 22 / 1.2787x | 0.9980x | 1.000 | 1.002 | 1.033 | 1.041 |
| 4 | 0 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 0.9998x | 2 / 1.0005x | 0.9803x | 1.000 | 1.014 | 1.088 | 1.049 |
| 4 | 0 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9997x | 11 / 1.0233x | 0.9997x | 1.000 | 1.010 | 1.070 | 1.048 |
| 4 | 0 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9979x | 10 / 1.0707x | 0.9869x | 1.000 | 1.005 | 1.054 | 1.043 |
| 4 | 0 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9803x | 1.000 | 1.040 | 1.149 | 1.069 |
| 4 | 0 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9997x | 1.000 | 1.034 | 1.148 | 1.064 |
| 4 | 0 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9835x | 1.000 | 1.033 | 1.143 | 1.066 |
| 4 | 0 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9803x | 1.000 | 1.014 | 1.089 | 1.049 |
| 4 | 0 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9997x | 0 / 0.9997x | 0.9997x | 1.000 | 1.011 | 1.076 | 1.048 |
| 4 | 0 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9976x | 0 / 0.9996x | 0.9835x | 1.000 | 1.008 | 1.053 | 1.052 |
| 4 | 0 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9803x | 1.000 | 1.040 | 1.149 | 1.069 |
| 4 | 0 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9997x | 1.000 | 1.034 | 1.148 | 1.064 |
| 4 | 0 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9835x | 1.000 | 1.033 | 1.143 | 1.066 |
| 4 | 7 kg | 20 ms, quintic | 53 of 60 | 1.3633x | 53 / 1.3640x | 0.9991x | 1.000 | 1.000 | 1.000 | 1.081 |
| 4 | 7 kg | 5 ms, quintic | 51 of 60 | 1.2405x | 54 / 1.2643x | 0.9997x | 1.000 | 1.003 | 1.034 | 1.087 |
| 4 | 7 kg | 2 ms, quintic | 31 of 60 | 1.1466x | 48 / 1.1527x | 0.9995x | 1.000 | 1.008 | 1.053 | 1.089 |
| 4 | 7 kg | 20 ms, cubic | 53 of 60 | 1.5178x | 53 / 1.5178x | 0.9991x | 1.000 | 1.000 | 1.000 | 1.081 |
| 4 | 7 kg | 5 ms, cubic | 57 of 60 | 1.5054x | 57 / 1.5054x | 0.9997x | 1.000 | 1.003 | 1.034 | 1.087 |
| 4 | 7 kg | 2 ms, cubic | 57 of 60 | 1.4558x | 57 / 1.4558x | 0.9995x | 1.000 | 1.008 | 1.053 | 1.089 |
| 4 | 7 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 1.0000x | 1 / 1.0003x | 0.9979x | 1.050 | 1.055 | 1.150 | 1.154 |
| 4 | 7 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9999x | 34 / 1.0243x | 0.9981x | 1.046 | 1.046 | 1.115 | 1.123 |
| 4 | 7 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9997x | 39 / 1.0770x | 0.9981x | 1.022 | 1.024 | 1.065 | 1.103 |
| 4 | 7 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.133 | 1.122 | 1.338 | 1.207 |
| 4 | 7 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9981x | 1.124 | 1.116 | 1.335 | 1.215 |
| 4 | 7 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9990x | 0 / 0.9990x | 0.9981x | 1.112 | 1.107 | 1.291 | 1.188 |
| 4 | 7 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9990x | 0 / 0.9992x | 0.9979x | 1.050 | 1.055 | 1.151 | 1.154 |
| 4 | 7 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9990x | 0 / 0.9993x | 0.9981x | 1.049 | 1.048 | 1.116 | 1.127 |
| 4 | 7 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9987x | 0 / 0.9999x | 0.9981x | 1.031 | 1.033 | 1.075 | 1.111 |
| 4 | 7 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.133 | 1.122 | 1.338 | 1.207 |
| 4 | 7 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9993x | 0 / 0.9993x | 0.9981x | 1.124 | 1.116 | 1.335 | 1.215 |
| 4 | 7 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9990x | 0 / 0.9990x | 0.9981x | 1.112 | 1.107 | 1.291 | 1.188 |
| 5 | 0 kg | 20 ms, quintic | 16 of 60 | 1.2380x | 16 / 1.2386x | 0.9984x | 1.000 | 1.000 | 1.000 | 1.037 |
| 5 | 0 kg | 5 ms, quintic | 12 of 60 | 1.1098x | 14 / 1.1114x | 0.9979x | 1.000 | 1.002 | 1.033 | 1.037 |
| 5 | 0 kg | 2 ms, quintic | 7 of 60 | 1.0291x | 12 / 1.0890x | 0.9981x | 1.000 | 1.002 | 1.026 | 1.038 |
| 5 | 0 kg | 20 ms, cubic | 26 of 60 | 1.4064x | 26 / 1.4064x | 0.9984x | 1.000 | 1.000 | 1.000 | 1.037 |
| 5 | 0 kg | 5 ms, cubic | 19 of 60 | 1.3783x | 19 / 1.3783x | 0.9979x | 1.000 | 1.002 | 1.033 | 1.037 |
| 5 | 0 kg | 2 ms, cubic | 20 of 60 | 1.2600x | 20 / 1.2600x | 0.9981x | 1.000 | 1.002 | 1.026 | 1.038 |
| 5 | 0 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 0.9997x | 3 / 1.0008x | 0.9906x | 1.000 | 1.012 | 1.134 | 1.048 |
| 5 | 0 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 0.9992x | 8 / 1.0665x | 0.9907x | 1.000 | 1.008 | 1.065 | 1.044 |
| 5 | 0 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9979x | 11 / 1.0620x | 0.9887x | 1.000 | 1.003 | 1.047 | 1.041 |
| 5 | 0 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9420x | 1.000 | 1.037 | 1.164 | 1.057 |
| 5 | 0 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9646x | 1.000 | 1.032 | 1.205 | 1.051 |
| 5 | 0 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9887x | 1.000 | 1.030 | 1.141 | 1.054 |
| 5 | 0 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9906x | 1.000 | 1.012 | 1.135 | 1.048 |
| 5 | 0 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9984x | 0 / 0.9985x | 0.9708x | 1.000 | 1.010 | 1.066 | 1.044 |
| 5 | 0 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9974x | 0 / 0.9991x | 0.9870x | 1.000 | 1.007 | 1.053 | 1.048 |
| 5 | 0 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9420x | 1.000 | 1.037 | 1.164 | 1.057 |
| 5 | 0 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9646x | 1.000 | 1.032 | 1.205 | 1.051 |
| 5 | 0 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9986x | 0.9887x | 1.000 | 1.030 | 1.141 | 1.054 |
| 5 | 7 kg | 20 ms, quintic | 51 of 60 | 1.3724x | 51 / 1.3742x | 1.0000x | 1.000 | 1.000 | 1.000 | 1.073 |
| 5 | 7 kg | 5 ms, quintic | 51 of 60 | 1.2769x | 54 / 1.2772x | 0.9988x | 1.000 | 1.002 | 1.023 | 1.075 |
| 5 | 7 kg | 2 ms, quintic | 43 of 60 | 1.1305x | 51 / 1.1305x | 1.0000x | 1.000 | 1.004 | 1.046 | 1.078 |
| 5 | 7 kg | 20 ms, cubic | 52 of 60 | 1.5364x | 52 / 1.5364x | 1.0000x | 1.000 | 1.000 | 1.000 | 1.073 |
| 5 | 7 kg | 5 ms, cubic | 57 of 60 | 1.4380x | 57 / 1.4380x | 0.9988x | 1.000 | 1.002 | 1.023 | 1.075 |
| 5 | 7 kg | 2 ms, cubic | 56 of 60 | 1.4007x | 56 / 1.4007x | 1.0000x | 1.000 | 1.004 | 1.046 | 1.078 |
| 5 | 7 kg | 20 ms, quintic, 1 ms recheck | 0 of 60 | 1.0000x | 3 / 1.0009x | 0.9979x | 1.048 | 1.055 | 1.157 | 1.145 |
| 5 | 7 kg | 5 ms, quintic, 1 ms recheck | 0 of 60 | 1.0000x | 25 / 1.0255x | 0.9980x | 1.040 | 1.038 | 1.096 | 1.117 |
| 5 | 7 kg | 2 ms, quintic, 1 ms recheck | 0 of 60 | 0.9990x | 36 / 1.0888x | 0.9978x | 1.024 | 1.025 | 1.099 | 1.102 |
| 5 | 7 kg | 20 ms, cubic, 1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.116 | 1.117 | 1.379 | 1.206 |
| 5 | 7 kg | 5 ms, cubic, 1 ms recheck | 0 of 60 | 0.9990x | 0 / 0.9990x | 0.9980x | 1.129 | 1.116 | 1.295 | 1.203 |
| 5 | 7 kg | 2 ms, cubic, 1 ms recheck | 0 of 60 | 0.9996x | 0 / 0.9996x | 0.9980x | 1.110 | 1.106 | 1.350 | 1.196 |
| 5 | 7 kg | 20 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9990x | 0 / 0.9990x | 0.9979x | 1.049 | 1.055 | 1.157 | 1.146 |
| 5 | 7 kg | 5 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9986x | 0 / 0.9991x | 0.9980x | 1.042 | 1.039 | 1.096 | 1.117 |
| 5 | 7 kg | 2 ms, quintic, 0.1 ms recheck | 0 of 60 | 0.9990x | 0 / 0.9996x | 0.9844x | 1.033 | 1.034 | 1.110 | 1.110 |
| 5 | 7 kg | 20 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9994x | 0 / 0.9994x | 0.9979x | 1.116 | 1.117 | 1.379 | 1.206 |
| 5 | 7 kg | 5 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9990x | 0 / 0.9990x | 0.9980x | 1.129 | 1.116 | 1.295 | 1.203 |
| 5 | 7 kg | 2 ms, cubic, 0.1 ms recheck | 0 of 60 | 0.9996x | 0 / 0.9996x | 0.9980x | 1.110 | 1.106 | 1.350 | 1.196 |

### Over the runs: range of over-the-limit counts, worst, median ratios

| payload | variant | over at 1 ms | worst at 1 ms | over at 0.1 ms | median / current | mean / current | median / TOTG |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 kg | 20 ms, quintic | 16 to 22 | 1.093x to 1.241x | 16 to 22 (worst 1.2433x) | 1.000 to 1.000 | 1.000 to 1.000 | 1.033 to 1.037 |
| 0 kg | 5 ms, quintic | 11 to 15 | 1.103x to 1.153x | 13 to 17 (worst 1.2190x) | 1.000 to 1.000 | 1.001 to 1.002 | 1.034 to 1.037 |
| 0 kg | 2 ms, quintic | 5 to 8 | 1.029x to 1.077x | 10 to 17 (worst 1.1815x) | 1.000 to 1.000 | 1.002 to 1.003 | 1.038 to 1.041 |
| 0 kg | 20 ms, cubic | 24 to 28 | 1.270x to 1.406x | 24 to 28 (worst 1.4064x) | 1.000 to 1.000 | 1.000 to 1.000 | 1.033 to 1.037 |
| 0 kg | 5 ms, cubic | 19 to 23 | 1.241x to 1.599x | 19 to 23 (worst 1.5985x) | 1.000 to 1.000 | 1.001 to 1.002 | 1.034 to 1.037 |
| 0 kg | 2 ms, cubic | 20 to 26 | 1.251x to 1.559x | 20 to 26 (worst 1.5585x) | 1.000 to 1.000 | 1.002 to 1.003 | 1.038 to 1.041 |
| 0 kg | 20 ms, quintic, 1 ms recheck | 0 to 0 | 1.000x to 1.000x | 1 to 3 (worst 1.0008x) | 1.000 to 1.000 | 1.008 to 1.014 | 1.048 to 1.049 |
| 0 kg | 5 ms, quintic, 1 ms recheck | 0 to 0 | 0.999x to 1.000x | 5 to 11 (worst 1.0665x) | 1.000 to 1.000 | 1.006 to 1.011 | 1.042 to 1.048 |
| 0 kg | 2 ms, quintic, 1 ms recheck | 0 to 0 | 0.998x to 0.999x | 7 to 15 (worst 1.0707x) | 1.000 to 1.000 | 1.003 to 1.005 | 1.041 to 1.046 |
| 0 kg | 20 ms, cubic, 1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9993x) | 1.000 to 1.000 | 1.036 to 1.045 | 1.057 to 1.069 |
| 0 kg | 5 ms, cubic, 1 ms recheck | 0 to 0 | 0.998x to 0.999x | 0 to 0 (worst 0.9991x) | 1.000 to 1.000 | 1.029 to 1.034 | 1.049 to 1.064 |
| 0 kg | 2 ms, cubic, 1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9986x) | 1.000 to 1.000 | 1.028 to 1.037 | 1.054 to 1.066 |
| 0 kg | 20 ms, quintic, 0.1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9989x); worst at 0.02 ms 0.9989x | 1.000 to 1.000 | 1.008 to 1.014 | 1.048 to 1.049 |
| 0 kg | 5 ms, quintic, 0.1 ms recheck | 0 to 0 | 0.998x to 1.000x | 0 to 0 (worst 0.9997x); worst at 0.02 ms 0.9997x | 1.000 to 1.000 | 1.007 to 1.012 | 1.042 to 1.048 |
| 0 kg | 2 ms, quintic, 0.1 ms recheck | 0 to 0 | 0.997x to 0.998x | 0 to 0 (worst 0.9998x); worst at 0.02 ms 1.0010x | 1.000 to 1.000 | 1.007 to 1.008 | 1.045 to 1.052 |
| 0 kg | 20 ms, cubic, 0.1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9993x); worst at 0.02 ms 0.9993x | 1.000 to 1.000 | 1.036 to 1.045 | 1.057 to 1.069 |
| 0 kg | 5 ms, cubic, 0.1 ms recheck | 0 to 0 | 0.998x to 0.999x | 0 to 0 (worst 0.9991x); worst at 0.02 ms 0.9991x | 1.000 to 1.000 | 1.029 to 1.034 | 1.049 to 1.064 |
| 0 kg | 2 ms, cubic, 0.1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9986x); worst at 0.02 ms 0.9986x | 1.000 to 1.000 | 1.028 to 1.037 | 1.054 to 1.066 |
| 7 kg | 20 ms, quintic | 50 to 53 | 1.311x to 1.441x | 50 to 53 (worst 1.4446x) | 1.000 to 1.000 | 1.000 to 1.000 | 1.073 to 1.081 |
| 7 kg | 5 ms, quintic | 50 to 54 | 1.199x to 1.277x | 50 to 56 (worst 1.2772x) | 1.000 to 1.000 | 1.000 to 1.003 | 1.075 to 1.087 |
| 7 kg | 2 ms, quintic | 31 to 43 | 1.086x to 1.147x | 47 to 51 (worst 1.1866x) | 1.000 to 1.000 | 1.004 to 1.010 | 1.078 to 1.091 |
| 7 kg | 20 ms, cubic | 52 to 54 | 1.476x to 1.662x | 52 to 54 (worst 1.6616x) | 1.000 to 1.000 | 1.000 to 1.000 | 1.073 to 1.081 |
| 7 kg | 5 ms, cubic | 57 to 58 | 1.375x to 1.635x | 57 to 58 (worst 1.6349x) | 1.000 to 1.000 | 1.000 to 1.003 | 1.075 to 1.087 |
| 7 kg | 2 ms, cubic | 56 to 58 | 1.398x to 1.565x | 56 to 58 (worst 1.5650x) | 1.000 to 1.000 | 1.004 to 1.010 | 1.078 to 1.091 |
| 7 kg | 20 ms, quintic, 1 ms recheck | 0 to 0 | 1.000x to 1.000x | 1 to 8 (worst 1.0024x) | 1.033 to 1.050 | 1.042 to 1.057 | 1.125 to 1.154 |
| 7 kg | 5 ms, quintic, 1 ms recheck | 0 to 0 | 1.000x to 1.000x | 25 to 34 (worst 1.0255x) | 1.040 to 1.048 | 1.037 to 1.046 | 1.117 to 1.130 |
| 7 kg | 2 ms, quintic, 1 ms recheck | 0 to 0 | 0.999x to 1.000x | 31 to 39 (worst 1.1157x) | 1.020 to 1.029 | 1.023 to 1.028 | 1.102 to 1.109 |
| 7 kg | 20 ms, cubic, 1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9994x) | 1.110 to 1.133 | 1.109 to 1.122 | 1.196 to 1.209 |
| 7 kg | 5 ms, cubic, 1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9993x) | 1.117 to 1.129 | 1.108 to 1.117 | 1.203 to 1.217 |
| 7 kg | 2 ms, cubic, 1 ms recheck | 0 to 0 | 0.999x to 1.000x | 0 to 0 (worst 0.9997x) | 1.110 to 1.123 | 1.100 to 1.118 | 1.188 to 1.208 |
| 7 kg | 20 ms, quintic, 0.1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9992x); worst at 0.02 ms 0.9992x | 1.033 to 1.050 | 1.043 to 1.058 | 1.126 to 1.154 |
| 7 kg | 5 ms, quintic, 0.1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9995x); worst at 0.02 ms 0.9995x | 1.042 to 1.049 | 1.039 to 1.048 | 1.117 to 1.131 |
| 7 kg | 2 ms, quintic, 0.1 ms recheck | 0 to 0 | 0.999x to 1.000x | 0 to 0 (worst 1.0000x); worst at 0.02 ms 1.0011x | 1.031 to 1.038 | 1.030 to 1.037 | 1.110 to 1.120 |
| 7 kg | 20 ms, cubic, 0.1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9994x); worst at 0.02 ms 0.9994x | 1.110 to 1.133 | 1.109 to 1.122 | 1.196 to 1.209 |
| 7 kg | 5 ms, cubic, 0.1 ms recheck | 0 to 0 | 0.999x to 0.999x | 0 to 0 (worst 0.9993x); worst at 0.02 ms 0.9993x | 1.117 to 1.129 | 1.108 to 1.117 | 1.203 to 1.217 |
| 7 kg | 2 ms, cubic, 0.1 ms recheck | 0 to 0 | 0.999x to 1.000x | 0 to 0 (worst 0.9997x); worst at 0.02 ms 0.9997x | 1.110 to 1.123 | 1.100 to 1.118 | 1.188 to 1.208 |

The per-run tables are in `results/interpolation/summary.md`.

**What it shows:**

* **No recheck: nothing reaches 0.**
  * Dropping the accelerations, so the controller uses a cubic, makes
    it worse at both payloads: 52 to 54 of 60 at 7 kg, worst up to
    1.66x.
  * Denser waypoints help only partly. The best is the 2 ms quintic,
    still over on 31 to 43 of 60 at 7 kg at 1 ms, and 47 to 51 at
    0.1 ms.
* **A recheck at 1 ms reaches 0 at 1 ms, by construction, but not at
  0.1 ms for the quintic.**
  * Between the 1 ms probes, the quintic still peaks over the limit:
    25 to 39 of 60 at 7 kg with 5 ms or 2 ms waypoints, worst 1.116x.
    With 20 ms waypoints it is 1 to 8 of 60, worst 1.0024x.
  * A controller running at 1 kHz is not aligned with these probes, so
    a 1 ms check is not enough for a quintic.
* **The cubic with a recheck is 0 at every step tried.** Its
  acceleration is linear within a segment, so its extremes sit at the
  segment ends, which are always probed. But it costs about twice as
  much time: median 11 to 13 % at 7 kg, and a mean of 3 to 4.5 % at
  0 kg.
* **The quintic with a 0.1 ms recheck is 0 at 0.1 ms in every run.**
  * With 20 ms or 5 ms waypoints, it is also under the limit when
    checked every 0.02 ms: worst 0.9992x and 0.9995x.
  * With 2 ms waypoints it is not: 1.0011x at 0.02 ms, because the
    segments are only 20 probes long.
  * **Cost of the 20 ms quintic with the 0.1 ms recheck:**
    * at 7 kg, a median of 3.3 to 5.0 % and a mean of 4.3 to 5.8 %;
    * at 0 kg, a median of 0 and a mean of 0.8 to 1.4 %;
    * against TOTG, a median of 1.126 to 1.154 at 7 kg and 1.048 to
      1.049 at 0 kg, where the current output is 1.073 to 1.081 and
      1.033 to 1.037.
  * The 5 ms quintic costs about the same, with a mean of 3.9 to 4.8 %
    at 7 kg, for four times as many waypoints.
* **Computation:**
  * The 0.1 ms recheck adds a median of 28 to 31 ms per trajectory at
    0 kg and 44 to 48 ms at 7 kg, at most 142 ms, on top of the
    plugin's own 46 to 52 ms.
  * The 1 ms recheck adds 3 to 9 ms.
  * The durations from the 1 ms and 0.1 ms rechecks on 20 ms
    waypoints agree to within 0.001 in median. So converging at 1 ms
    and confirming with a single 0.1 ms pass may cost less computation
    for the same result. That has not been measured.

**Candidate for step 2:** keep the 20 ms waypoints with accelerations,
and add a recheck on `joint_trajectory_controller`'s own interpolation
at a 0.1 ms step that stretches the whole trajectory when it is over.

**Not covered:**

* A real controller run.
* What the controller does with its first segment when the arm's
  measured state differs from the first waypoint.
* Controllers other than `joint_trajectory_controller` 4.43.1 with its
  default spline interpolation.
* A check finer than 0.02 ms.

## 5. The plugin certifies what the controller executes

This is step 2 of the fix. The core library has a new
`tat::ControllerRecheck`, in `include/tat/controller_interpolation.hpp`.
It takes the timed waypoints and runs these steps:

1. It evaluates the quintic `joint_trajectory_controller` fits between
   every two waypoints, using the library's own copy of that quintic.
   The library does not depend on ros2_controllers.
2. It probes the quintic.
3. Where any probe is over a limit, it stretches the whole trajectory
   by the factor that tau(s) = g + (tau - g) / s^2 gives, on the same
   waypoints: times times s, velocities over s, accelerations over s^2.
4. It repeats until the probes are inside.

`TrajectoryCertifier` runs it after the waypoint recheck. It is **off by
default in the library**, so the alignment tests against the prototype
are untouched. The ROS wrapper turns it **on**, with the parameter
`controller_recheck`. The adapter now refuses a trajectory whose
interpolated motion is still over a limit, and it logs the stretch it
applied.

### How to probe

Four strategies were compared on the 60 test queries, five runs, on
the shipped 20 ms output at 0 and 7 kg. Each was the library recheck,
timed alone. The result of each was judged through
`joint_trajectory_controller`'s own compiled interpolation, every 1,
0.1 and 0.02 ms.

* **A:** probe every 0.1 ms.
* **B:** probe every 1 ms, plus each axis's acceleration extrema in each
  segment, from the roots of the quintic's jerk, which is quadratic,
  plus both ends of every segment.
* **C:** probe every 1 ms until inside, then every 0.1 ms until inside.
* **D:** run B until inside, then every 0.1 ms until inside.

"Stretch" is the duration over the shipped output's. The times are
the recheck's own, in milliseconds, on top of the plugin's solve.

| payload | strategy | over at 0.02 ms | worst at 0.02 ms | median stretch | mean stretch | recheck median ms | recheck P95 ms |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 kg | A: every 0.1 ms | 0 to 0 | 0.9986x | 1.000 to 1.000 | 1.006 to 1.013 | 10.9 to 12.5 | 23.7 to 29.1 |
| 0 kg | B: 1 ms + acceleration extrema | 0 to 0 | 0.9995x | 1.000 to 1.000 | 1.006 to 1.013 | 1.8 to 2.1 | 4.1 to 5.0 |
| 0 kg | C: 1 ms, then 0.1 ms | 0 to 0 | 0.9999x | 1.000 to 1.000 | 1.006 to 1.013 | 10.2 to 12.1 | 18.0 to 23.2 |
| 0 kg | D: B, then 0.1 ms | 0 to 0 | 0.9995x | 1.000 to 1.000 | 1.006 to 1.013 | 9.9 to 11.4 | 20.4 to 23.3 |
| 7 kg | A: every 0.1 ms | 0 to 0 | 0.9992x | 1.042 to 1.052 | 1.046 to 1.057 | 15.8 to 18.5 | 35.1 to 40.1 |
| 7 kg | B: 1 ms + acceleration extrema | 0 to 2 | 1.0015x | 1.042 to 1.052 | 1.046 to 1.057 | 2.8 to 3.0 | 5.9 to 6.8 |
| 7 kg | C: 1 ms, then 0.1 ms | 0 to 0 | 1.0000x | 1.042 to 1.052 | 1.046 to 1.057 | 11.4 to 13.1 | 22.6 to 29.0 |
| 7 kg | D: B, then 0.1 ms | 0 to 0 | 0.9993x | 1.042 to 1.052 | 1.046 to 1.057 | 11.4 to 13.7 | 22.6 to 27.7 |

The per-run tables are in `results/probing/summary.md`.

**Which strategy:**

* **B is about six times cheaper, but not 0.** It is over on up to 2 of
  60 at 7 kg on the 0.02 ms check, worst 1.0015x. An acceleration peak
  is not quite a torque peak, because torque also depends on velocity
  and configuration. The library test caught the same thing on 2 of
  the 36 golden loaded trials.
* **C is never over, but has no headroom.** Its worst is 0.99999 of a
  limit, because its second stage stretches only when it finds
  something over, so it adds no margin.
* **D is never over, worst 0.9995x**, and is about a quarter faster than
  A at 7 kg.
* **A is never over, worst 0.9992x**, and is the simplest.

The rule fixed before the comparison was "B if it is 0 and faster, otherwise A", so the
**default is A**. All four give the same stretch.

The library's quintic matches the controller's code to 4.4e-5 rad/s^2
on every query of every run, and to 1.2e-6 in worst utilization. In
the demo package's test, on random waypoints at whole nanoseconds, it
matches to 4.8e-8 rad/s^2.

### End to end

The plugin was run through the MoveIt adapter, as shipped after the
change, Release build, five runs: `results/followup/controller_recheck/`.
Each cell below is the number of queries over the limit, out of 60,
then the worst multiple.

| run | payload | 20 ms waypoints | 1 ms, controller quintic (b) | plugin / TOTG, median |
| --- | --- | --- | --- | --- |
| 1 | 0 kg | 0, 0.9911x | **0, 0.9986x** | 1.042 |
| 1 | 7 kg | 0, 0.9979x | **0, 0.9991x** | 1.143 |
| 2 | 0 kg | 0, 0.9622x | **0, 0.9986x** | 1.051 |
| 2 | 7 kg | 0, 0.9979x | **0, 0.9992x** | 1.140 |
| 3 | 0 kg | 0, 0.9686x | **0, 0.9986x** | 1.041 |
| 3 | 7 kg | 0, 0.9979x | **0, 0.9991x** | 1.144 |
| 4 | 0 kg | 0, 0.9528x | **0, 0.9986x** | 1.049 |
| 4 | 7 kg | 0, 0.9979x | **0, 0.9989x** | 1.146 |
| 5 | 0 kg | 0, 0.9638x | **0, 0.9986x** | 1.047 |
| 5 | 7 kg | 0, 0.9984x | **0, 0.9991x** | 1.125 |

* **Before the change** (section 1): 51 to 55 of 60 were over under (b)
  at 7 kg, and 13 to 20 of 60 at 0 kg.
* **The price, in duration:** the median plugin/TOTG ratio at
  60 rad/s^2 went from 1.074 to 1.088 to 1.125 to 1.146 at 7 kg, and
  from 1.029 to 1.038 to 1.041 to 1.051 at 0 kg.
* **No plan refused:** none of the 3,600 plugin plans in these runs was
  refused.
* **The price, in computation:** `adapt()` now takes a median of 55 to
  60 ms at 0 kg and 65 to 71 ms at 7 kg; P95 72 to 96 ms, max 145 ms.
  Section 2's figures before the change were 44 to 50 ms.
* **The library's cubic, interpolation (a), still goes over.** That
  is the library's construction, not what the controller runs, and
  the stretched waypoints are spaced more widely than 20 ms.
* **The grid, rerun with the change:** E1 to E3 still hold, and the
  plugin is 0 over at 20 ms in every cell. The per-cell plugin ratios
  are in that directory's `summary.md`.

**Not covered:**

* A real controller run.
* The first segment, when the measured state differs from the first
  waypoint.
* Other controllers, or `joint_trajectory_controller`'s other
  interpolation methods.

### Afterwards: the service, and CI

* **The certification service judges what the controller executes.**
  `certify_trajectory_node` now judges a trajectory it is handed on the
  controller's interpolation as well, with `controller_recheck` on, the
  default. The interpolation follows what the points carry, as in the
  controller: quintic, cubic or straight line. It is probed every
  0.1 ms. The library's cubic and straight line are held to the
  controller's compiled code in `test_controller_quintic`, as the
  quintic is.
* **CI runs that test.** CI and the Docker image install
  `joint_trajectory_controller` 4.43.1, pinned in `ci/versions.env` and
  checked after the install. The build fails if the controller is
  missing, and `ci/test.sh` fails unless the test's three cases ran.

## 6. Where the floor comes from

*Step 4 of the fix.* Section 3 found a floor of about 3.4 % in the
plugin's duration over TOTG's, where torque does not bind. The question
was whether that floor is the time-rescaling loop ported from the
prototype.

**Where the 2.8 % comes from.** The loop's median slowdown is 2.8 %:
the median `time_scale` over the prototype's 180 recorded trials is
1.0278 (`test/golden/trajectories`). By condition it is 1.0336
(baseline), 1.0325 (constrained, empty) and 1.0102 (constrained,
payload).

**How the floor was split.** `overhead_decomposition` takes each test
query and times it with TOTG and with the plugin, at the grid's four
acceleration limits, at 0 and 7 kg. On the same path, it splits the
plugin's duration over TOTG's into the factors the certifier applies in
turn:

* **TOPP-RA / TOTG:** TOPP-RA's own answer, against TOTG's;
* **rescaling loop:** the loop for velocity and acceleration at the
  samples;
* **torque recheck:** the waypoint torque recheck;
* **controller recheck:** the stretch for the controller's
  interpolation.

Their product is the plugin over TOTG. The setup: five runs, Release
build, the plugin as shipped, with both rechecks on. The final
durations equal the adapter's to 0 s, and nothing was refused. Data and
per-run tables: `results/followup/overhead/`.

Each cell is the range across the five runs of that run's median:

| payload | a (rad/s^2) | TOPP-RA / TOTG | rescaling loop | torque recheck | controller recheck | plugin / TOTG |
| --- | --- | --- | --- | --- | --- | --- |
| 0 kg | 10 | 1.0096 to 1.0133 | 1.0197 to 1.0228 | 1.0000 | 1.0000 | 1.0331 to 1.0379 |
| 0 kg | 20 | 1.0106 to 1.0139 | 1.0209 to 1.0234 | 1.0000 | 1.0000 | 1.0345 to 1.0404 |
| 0 kg | 40 | 1.0112 to 1.0145 | 1.0199 to 1.0256 | 1.0000 | 1.0000 | 1.0355 to 1.0376 |
| 0 kg | 60 | 1.0122 to 1.0158 | 1.0168 to 1.0233 | 1.0000 | 1.0000 | 1.0389 to 1.0479 |
| 7 kg | 10 | 1.0096 to 1.0145 | 1.0198 to 1.0233 | 1.0000 | 1.0000 | 1.0339 to 1.0401 |
| 7 kg | 20 | 1.0148 to 1.0243 | 1.0194 to 1.0231 | 1.0000 | 1.0000 | 1.0551 to 1.0622 |
| 7 kg | 40 | 1.0349 to 1.0572 | 1.0105 to 1.0149 | 1.0000 | 1.0271 to 1.0388 | 1.0932 to 1.1322 |
| 7 kg | 60 | 1.0534 to 1.0826 | 1.0015 to 1.0047 | 1.0000 | 1.0461 to 1.0557 | 1.1314 to 1.1525 |

Pooled over every run and acceleration at 0 kg, where torque does not
bind (n = 1200), the medians are:

* TOPP-RA / TOTG: **1.0124**;
* rescaling loop: **1.0212**;
* both rechecks: 1.0000;
* plugin / TOTG: 1.0382.

The rescaling loop is 62 % of the mean log ratio, and its median
per-query share is 0.70.

**The answer: mostly, but not entirely, and not 2.8 %.**

* **The loop is the larger part of the floor.** It costs a median 2.1 %
  on these paths, against 2.8 % over the prototype's trials.
* **The rest is TOPP-RA's own answer.** It is a median 1.2 % longer than
  TOTG's on the same path, although it is the shorter of the two on
  417 of the 1,200. Whether that is TOTG's 0.1 rad corner blending,
  TOPP-RA's discretization, or the spline fit is not separated here.
* **Neither recheck moves the floor.** Both have a median of exactly
  1.0000 at 0 kg.
* **At 7 kg the picture changes.** As torque starts to bind, the loop
  shrinks to 1.0015 to 1.0047 at 60 rad/s^2, and the controller recheck
  grows to 1.046 to 1.056: most of the 7 kg cost is now the stretch for
  the motion between the waypoints.

