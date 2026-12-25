# Results: judged on torque and on speed

[Back to the README](../README.md)

[The derating comparison](derating_controller_results.md) judged every
method on torque alone. The plugin's controller recheck looked at torque
alone too, and could certify a trajectory whose motion between the
waypoints was too fast. It has been fixed (`dbdc631`). This is the same
comparison run again with the plugin as it is now, and with speed judged
as well.

## What is judged, fixed before the runs

This section was committed before any run was made.

* **The same as before:** the queries, the planner, its seed and
  settings, the four methods, the payloads, five test runs and five
  replans of the tuning set, a Release build, and the two checks, (b)
  every 1 ms and (b-fine) every 0.1 ms, both through
  `joint_trajectory_controller`'s compiled interpolation.
* **The derating factors are not tuned again.** They are the ones
  committed in `c57a4e8`: global k = 0.083174, and per axis 1, 0.0937, 1,
  0.1113, 1, 0.1066, 1.
* **New: speed.** A query counts against a method when, on the same
  instants, torque is over its limit or |velocity| is over the published
  velocity limit of its joint. The tolerance is 0 for both, and both hold
  for every method alike. The two are counted apart, and so is either.
* **The rules for H1 to H3 stay as pre-registered**, with "over the
  limit" now meaning either. This rerun is not itself pre-registered.

* **Built from** `b7d1299`, the commit that added this section, in
  Release.
* **Data:** `ros/torque_aware_demo/results/torque_and_speed/`, with
  every run's tables in each `summary.md`.

## The verdicts

| hypothesis | verdict |
| --- | --- |
| H1: on the test set at 7 kg, the plugin is 0 over and its median duration is below TOTG-global's | **holds**, 5 of 5 runs. The median of plugin/TOTG-global is 0.700 to 0.712. |
| H2: at 0 kg, TOTG-global's median duration is at least 1.10 times the plugin's | **holds**, 5 of 5 runs. The median is 1.497 to 1.565. |
| H3: the plugin is 0 over at both payloads in every run, and TOTG-global is over on at least one test query at 7 kg in some run | **holds on speed only.** The plugin is 0 over. TOTG-global is over a velocity limit on 51 to 57 queries in every run, by at most 0.33 %. **On torque alone it would not have held:** TOTG-global was over a torque limit on none in any run under (b). |

## The test set

Five runs, 60 of 60 planned in each, nothing refused. Each cell is the
range across the runs, under (b); "either" counts queries over in torque
or in speed:

| payload | method | over torque, (b) | worst torque, (b) | over speed, (b) | worst speed, (b) | either, (b) | median duration / TOTG |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 7 kg | TOTG | 59 to 60 | 5.0113x to 5.9902x | 59 to 60 | 1.039791x to 1.054420x | 60 | 1.000 |
| 7 kg | TOTG-global | 0 | 0.8803x to 0.9539x | 51 to 57 | 1.003174x to 1.003305x | 51 to 57 | 1.557 to 1.640 |
| 7 kg | TOTG-per-axis | 1 to 4 | 1.0005x to 1.4876x | 53 to 57 | 1.009284x to 1.019128x | 53 to 57 | 1.351 to 1.419 |
| 7 kg | plugin | 0 | 0.9988x to 0.9992x | 0 | 0.998996x to 0.999370x | 0 | 1.112 to 1.150 |
| 0 kg | TOTG | 21 to 29 | 1.8032x to 1.9173x | 59 to 60 | 1.039791x to 1.054420x | 59 to 60 | 1.000 |
| 0 kg | TOTG-global | 0 | 0.3874x to 0.4051x | 51 to 57 | 1.003174x to 1.003305x | 51 to 57 | 1.557 to 1.640 |
| 0 kg | TOTG-per-axis | 0 | 0.4131x to 0.4470x | 53 to 57 | 1.009284x to 1.019128x | 53 to 57 | 1.351 to 1.419 |
| 0 kg | plugin | 0 | 0.9986x | 0 | 0.998995x to 0.999418x | 0 | 1.041 to 1.051 |

| run | plugin over 7 kg | plugin over 0 kg | global over 7 kg | median plugin/global 7 kg | median global/plugin 0 kg | median per-axis/plugin 0 kg | median plugin/per-axis 7 kg |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 0 | 0 | 55 | 0.712 | 1.497 | 1.320 | 0.831 |
| 2 | 0 | 0 | 56 | 0.701 | 1.565 | 1.346 | 0.805 |
| 3 | 0 | 0 | 51 | 0.703 | 1.518 | 1.318 | 0.842 |
| 4 | 0 | 0 | 57 | 0.712 | 1.539 | 1.328 | 0.840 |
| 5 | 0 | 0 | 55 | 0.700 | 1.500 | 1.285 | 0.840 |

* **At the waypoints no TOTG variant exceeds a velocity limit.** The
  largest is 1.000000. All of the excess is the controller's quintic
  between them, the same cause as for torque.
* **How far over in speed.** Of the 60 test queries at 7 kg, the number
  more than 1 % over a velocity limit, per run: stock TOTG 51 to 55,
  global derating 0, per-axis derating 0 to 2. More than 0.1 % over:
  57 to 60, 35 to 42 and 47 to 50.
* **What that means for derated TOTG.** On the same waypoints, slowing
  down by some factor divides every velocity by it, so 0.33 % more time
  would clear global derating's speed on every test query. Its count is
  the zero tolerance speaking. Its cost is its duration, 1.557 to 1.640
  times stock TOTG's.
* **Per-axis derating** also goes over in torque, on 1 to 4 test queries
  per run, worst 1.49x.

## Exploratory: the tuning set, replanned

The TOTG and plugin rows are the first results table of
[measurements.md](measurements.md).

| payload | method | over torque, (b) | worst torque, (b) | over speed, (b) | worst speed, (b) | either, (b) | median duration / TOTG |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 7 kg | TOTG | 59 | 4.6037x to 5.4133x | 58 to 60 | 1.033762x to 1.042620x | 60 | 1.000 |
| 7 kg | TOTG-global | 0 | 0.8570x to 0.9267x | 47 to 51 | 1.002625x to 1.003811x | 47 to 51 | 1.555 to 1.666 |
| 7 kg | TOTG-per-axis | 0 to 1 | 0.9685x to 1.0506x | 54 to 57 | 1.006433x to 1.015647x | 54 to 57 | 1.384 to 1.416 |
| 7 kg | plugin | 0 | 0.9989x to 0.9998x | 0 | 0.998998x to 0.999000x | 0 | 1.138 to 1.165 |
| 0 kg | TOTG | 21 to 28 | 1.7398x to 1.8008x | 58 to 60 | 1.033762x to 1.042620x | 58 to 60 | 1.000 |
| 0 kg | TOTG-global | 0 | 0.3896x to 0.4080x | 47 to 51 | 1.002625x to 1.003811x | 47 to 51 | 1.555 to 1.666 |
| 0 kg | TOTG-per-axis | 0 | 0.4310x to 0.4312x | 54 to 57 | 1.006433x to 1.015647x | 54 to 57 | 1.384 to 1.416 |
| 0 kg | plugin | 0 | 0.9986x to 0.9995x | 0 | 0.998975x to 0.999461x | 0 | 1.042 to 1.048 |

| run | plugin over 7 kg | plugin over 0 kg | global over 7 kg | median plugin/global 7 kg | median global/plugin 0 kg | median per-axis/plugin 0 kg | median plugin/per-axis 7 kg |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 0 | 0 | 51 | 0.709 | 1.564 | 1.360 | 0.835 |
| 2 | 0 | 0 | 48 | 0.725 | 1.506 | 1.334 | 0.834 |
| 3 | 0 | 0 | 47 | 0.706 | 1.564 | 1.361 | 0.825 |
| 4 | 0 | 0 | 50 | 0.709 | 1.592 | 1.361 | 0.833 |
| 5 | 0 | 0 | 51 | 0.706 | 1.568 | 1.353 | 0.834 |

## Checked every 0.1 ms

(b-fine), which decides nothing. The test set:

| payload | method | over torque, (b-fine) | worst torque, (b-fine) | over speed, (b-fine) | worst speed, (b-fine) | either, (b-fine) |
| --- | --- | --- | --- | --- | --- | --- |
| 7 kg | TOTG | 59 to 60 | 5.0113x to 6.1367x | 59 to 60 | 1.040131x to 1.054422x | 60 |
| 7 kg | TOTG-global | 0 to 1 | 0.8816x to 1.0203x | 51 to 57 | 1.003190x to 1.003317x | 51 to 57 |
| 7 kg | TOTG-per-axis | 1 to 4 | 1.0006x to 1.5817x | 53 to 57 | 1.009302x to 1.019206x | 53 to 57 |
| 7 kg | plugin | 0 | 0.9989x to 0.9992x | 0 | 0.999002x to 0.999579x | 0 |
| 0 kg | TOTG | 22 to 29 | 1.8058x to 2.7311x | 59 to 60 | 1.040131x to 1.054422x | 59 to 60 |
| 0 kg | TOTG-global | 0 | 0.3875x to 0.4746x | 51 to 57 | 1.003190x to 1.003317x | 51 to 57 |
| 0 kg | TOTG-per-axis | 0 | 0.4131x to 0.6001x | 53 to 57 | 1.009302x to 1.019206x | 53 to 57 |
| 0 kg | plugin | 0 | 0.9986x | 0 | 0.999003x to 0.999473x | 0 |

The tuning set, replanned:

| payload | method | over torque, (b-fine) | worst torque, (b-fine) | over speed, (b-fine) | worst speed, (b-fine) | either, (b-fine) |
| --- | --- | --- | --- | --- | --- | --- |
| 7 kg | TOTG | 59 | 4.6064x to 5.4175x | 58 to 60 | 1.033838x to 1.042649x | 60 |
| 7 kg | TOTG-global | 0 to 1 | 0.8640x to 1.2243x | 47 to 51 | 1.002656x to 1.003817x | 47 to 51 |
| 7 kg | TOTG-per-axis | 0 to 2 | 0.9774x to 1.6181x | 54 to 58 | 1.006436x to 1.015658x | 54 to 58 |
| 7 kg | plugin | 0 | 0.9993x to 0.9998x | 0 | 0.999002x to 0.999003x | 0 |
| 0 kg | TOTG | 21 to 28 | 1.7402x to 1.8016x | 58 to 60 | 1.033838x to 1.042649x | 58 to 60 |
| 0 kg | TOTG-global | 0 | 0.3921x to 0.5375x | 47 to 51 | 1.002656x to 1.003817x | 47 to 51 |
| 0 kg | TOTG-per-axis | 0 | 0.4347x to 0.6092x | 54 to 58 | 1.006436x to 1.015658x | 54 to 58 |
| 0 kg | plugin | 0 | 0.9986x to 1.0000x | 0 | 0.999001x to 0.999487x | 0 |

The plugin is over nothing here either. Global derating is over a torque
limit on one test query in one run (1.020x), and on one replanned tuning
query in two (1.224x); under (b) it is over on none.

## Against the previous version

The paths are planned afresh in every run and MoveIt does not repeat
them, so these differences are planning and the fix together:

| | previous, torque only | now |
| --- | --- | --- |
| tuning set, 7 kg: TOTG over torque, worst | 59, 4.624x to 5.377x | 59, 4.604x to 5.413x |
| tuning set, 7 kg: plugin / TOTG duration | 1.133 to 1.167 | 1.138 to 1.165 |
| test set, 7 kg: TOTG over torque, worst | 60, 4.640x to 5.650x | 59 to 60, 5.011x to 5.990x |
| test set, 7 kg: global derating over torque, worst | 0 to 1, 0.887x to 1.031x | 0, 0.880x to 0.954x |
| test set, 7 kg: per-axis derating over torque, worst | 0 to 3, 0.981x to 1.281x | 1 to 4, 1.001x to 1.488x |
| test set, 7 kg: plugin / TOTG duration | 1.143 to 1.150 | 1.112 to 1.150 |
| test set, 7 kg: plugin / global derating duration | 0.699 to 0.722 | 0.700 to 0.712 |
| test set, 0 kg: plugin / TOTG duration | 1.045 to 1.048 | 1.041 to 1.051 |

No run recorded speed before, so how many of the plugin's own results
were too fast in the previous version is not known for those paths.

## What the fix changed, on identical paths

To see the fix alone, the library before it (`d743d0d`) and after it
(`dbdc631`) timed the same recorded paths: the prototype's 180 trials in
`test/golden`, at 0, 2 and 7 kg. That is 540 timings, though many of the
trials share a path.

* **21 of the 540 changed, and they are exactly the 21 that were over a
  velocity limit before.** The other 519 are identical bit for bit.
* **How far over they were:** at most 1.57 %. Each now peaks at 99.9 %.
* **What it costs them:** 0.30 % to 1.67 % more duration.
* **None of the 21 is at 7 kg,** but that is these paths: two of the
  three paths behind the README's earlier figures were 1.1 to 1.2 % too
  fast at 7 kg. See [results.md](results.md#full-torque-curves).

## Computation time

The wall time of each `adapt()` call, measured as in
[followup_results.md](followup_results.md#2-computation-time) with the
same Release build as above, five runs of 60 calls per row on the test
set at 60 rad/s^2. Range of each statistic across the runs:

| | median (ms) | P95 (ms) | max (ms) |
| --- | --- | --- | --- |
| TOTG | 0.83 to 1.08 | 2.57 to 4.34 | 4.03 to 7.16 |
| plugin, 0 kg | 58.39 to 60.85 | 73.25 to 80.03 | 77.73 to 95.58 |
| plugin, 7 kg | 60.79 to 72.85 | 81.39 to 91.95 | 93.06 to 114.42 |

Before speed was checked the plugin's medians were 55 to 60 ms at 0 kg
and 65 to 71 ms at 7 kg, on other plans. The data is in
`results/torque_and_speed/timing/`.

## Not verified

* A real controller. Everything here is the controller's interpolation
  code, called offline.
* Acceleration between the waypoints, which nothing here judges.
