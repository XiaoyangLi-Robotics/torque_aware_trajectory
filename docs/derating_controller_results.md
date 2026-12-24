# Results: the derating comparison, judged on what the controller executes

[Back to the README](../README.md)

> Judged on torque alone, with the plugin as it was. The same
> comparison with speed judged too, and the plugin that checks it, is in
> [torque_and_speed_results.md](torque_and_speed_results.md), and those
> are the numbers the README shows now.

This is the comparison
[pre-registered here](derating_controller_preregistration.md), run as
written there except where "Deviations" below says otherwise. It
repeats [the first derating comparison](derating_results.md) with "over
the limit" judged by check **(b)**. That check runs
`joint_trajectory_controller`'s own compiled interpolation, release
4.43.1, over each method's delivered waypoints, every 1 ms and at
every waypoint. **(b-fine)** is the same every 0.1 ms. It was recorded
and decides nothing.

* **Plugin:** shipped as of commit `06f155f`, with the controller
  recheck on.
* **Runs:** Release build, five test runs and five exploratory replans
  of the tuning set.
* **Data:** `ros/torque_aware_demo/results/derating_controller/`.
* **Harness:** `src/derating_controller.cpp`.
* **Summaries:** `scripts/summarize_derating_controller.py`.

## The verdicts

| hypothesis | verdict |
| --- | --- |
| H1: on the test set at 7 kg, the plugin is 0 over and its median duration is below TOTG-global's | **holds**, 5 of 5 runs. The median of plugin/TOTG-global is 0.699 to 0.722. |
| H2: at 0 kg, TOTG-global's median duration is at least 1.10 times the plugin's | **holds**, 5 of 5 runs. The median is 1.493 to 1.543. |
| H3: the plugin is 0 over at both payloads in every run, and TOTG-global is over on at least one test query at 7 kg in some run | **holds**, but narrowly. TOTG-global was over on 1 query, in run 2 only, at 1.031x. |

H1(a) and H3(a) restate a result already measured for the plugin
before this was pre-registered; the pre-registration says so. What is
new is everything about derated TOTG.

## Tuning

These were fitted on the tuning set at 7 kg under (b), and committed
before the first test run, in `c57a4e8`:

| | under (b), this comparison | at the samples, the first comparison |
| --- | --- | --- |
| global k | **0.083174** | 0.136953 |
| per-axis k | 1, 0.0937, 1, 0.1113, 1, 0.1066, 1 | 0.1370, 0.1646, 0.1459, 1, 0.1518, 0.1746, 0.1442 |

* **The global factor fell by 39 %.** The motion between the samples is
  what TOTG's acceleration had to be derated for.
* **The diagnostic scan** has its first violation at k = 0.10: 1 query,
  1.103x. Above that it is not monotone: 56 over at 0.65, then 54 at
  0.70. That is above the first violation, so it does not affect the
  bisection.
* **The per-axis TOTG check:** at a uniform k it reproduced the stock
  adapter's durations exactly, a difference of 0 s.
* **The per-axis factors look different, not just smaller.** The ascent
  left axes 1, 3, 5 and 7 at 1. In the first comparison only axis 4
  was left at 1. I have not looked into why.

Files: `coefficients.yaml`, `tuning_trace.csv` and `tune.log` in the
same directory.

## The test set

Five runs, 60 of 60 planned in each. No refusals by any method. Each
cell is the range across the runs:

| payload | method | over, (b) | worst, (b) | over, (b-fine) | worst, (b-fine) | median duration / TOTG |
| --- | --- | --- | --- | --- | --- | --- |
| 7 kg | TOTG | 60 | 4.6396x to 5.6497x | 60 | 4.9818x to 6.5336x | 1.000 |
| 7 kg | TOTG-global | 0 to 1 | 0.8866x to 1.0310x | 0 to 2 | 0.8870x to 1.0613x | 1.557 to 1.635 |
| 7 kg | TOTG-per-axis | 0 to 3 | 0.9814x to 1.2813x | 0 to 3 | 0.9950x to 1.2833x | 1.328 to 1.388 |
| 7 kg | plugin | 0 | 0.9988x to 0.9990x | 0 | 0.9989x to 0.9992x | 1.143 to 1.150 |
| 0 kg | TOTG | 25 to 29 | 1.7045x to 1.8444x | 25 to 30 | 1.7776x to 1.9578x | 1.000 |
| 0 kg | TOTG-global | 0 | 0.3757x to 0.4222x | 0 | 0.3780x to 0.4550x | 1.557 to 1.635 |
| 0 kg | TOTG-per-axis | 0 | 0.4116x to 0.4350x | 0 | 0.4116x to 0.4498x | 1.328 to 1.388 |
| 0 kg | plugin | 0 | 0.9986x to 0.9999x | 0 | 0.9986x to 1.0000x | 1.045 to 1.048 |

Per run, under (b):

| run | plugin over 7 kg | plugin over 0 kg | global over 7 kg | median plugin/global 7 kg | median global/plugin 0 kg | median per-axis/plugin 0 kg | median plugin/per-axis 7 kg |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 0 | 0 | 0 | 0.699 | 1.515 | 1.319 | 0.821 |
| 2 | 0 | 0 | 1 | 0.711 | 1.500 | 1.332 | 0.842 |
| 3 | 0 | 0 | 0 | 0.722 | 1.493 | 1.270 | 0.862 |
| 4 | 0 | 0 | 0 | 0.699 | 1.543 | 1.317 | 0.839 |
| 5 | 0 | 0 | 0 | 0.710 | 1.526 | 1.327 | 0.833 |

```
H1 held in 5 of 5 runs -> holds
H2 held in 5 of 5 runs -> holds
H3 (a) plugin 0 over at 0 and 7 kg in 5 of 5 runs; (b) global over at 7 kg in 1 of 5 runs -> holds
```

Per-run tables at every check are in `test/summary.md`.

## Exploratory: the tuning set, replanned

As in the first comparison, the tuning queries were replanned five
times and timed with the frozen factors. This decides nothing. Its
TOTG and plugin rows are the numbers the README's first results table
showed until speed was judged too.

| payload | method | over, (b) | worst, (b) | over, (b-fine) | worst, (b-fine) | median duration / TOTG |
| --- | --- | --- | --- | --- | --- | --- |
| 7 kg | TOTG | 59 | 4.6235x to 5.3771x | 59 | 4.6817x to 8.2600x | 1.000 |
| 7 kg | TOTG-global | 0 | 0.8564x to 0.9078x | 0 to 1 | 0.8589x to 1.2289x | 1.614 to 1.696 |
| 7 kg | TOTG-per-axis | 0 to 2 | 0.9678x to 1.5821x | 0 to 2 | 0.9745x to 1.5825x | 1.391 to 1.407 |
| 7 kg | plugin | 0 | 0.9988x to 0.9992x | 0 | 0.9993x | 1.133 to 1.167 |
| 0 kg | TOTG | 26 to 29 | 1.6032x to 1.8051x | 27 to 29 | 1.7918x to 2.6758x | 1.000 |
| 0 kg | TOTG-global | 0 | 0.3842x to 0.4058x | 0 | 0.3850x to 0.5394x | 1.614 to 1.696 |
| 0 kg | TOTG-per-axis | 0 | 0.4307x to 0.4368x | 0 | 0.4335x to 0.4374x | 1.391 to 1.407 |
| 0 kg | plugin | 0 | 0.9986x to 0.9991x | 0 | 0.9986x to 0.9999x | 1.036 to 1.047 |

| run | plugin over 7 kg | plugin over 0 kg | global over 7 kg | median plugin/global 7 kg | median global/plugin 0 kg | median per-axis/plugin 0 kg | median plugin/per-axis 7 kg |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 0 | 0 | 0 | 0.710 | 1.549 | 1.343 | 0.835 |
| 2 | 0 | 0 | 0 | 0.726 | 1.547 | 1.351 | 0.833 |
| 3 | 0 | 0 | 0 | 0.716 | 1.549 | 1.334 | 0.834 |
| 4 | 0 | 0 | 0 | 0.702 | 1.610 | 1.361 | 0.833 |
| 5 | 0 | 0 | 0 | 0.723 | 1.543 | 1.337 | 0.835 |

```
H1 held in 5 of 5 runs -> holds
H2 held in 5 of 5 runs -> holds
H3 (a) plugin 0 over at 0 and 7 kg in 5 of 5 runs; (b) global over at 7 kg in 0 of 5 runs -> not supported: the coefficient transferred to the unseen queries without a violation
```

* **The first comparison found derating going over on replanned tuning
  queries.** There, judged at the samples, global derating went over
  on 0 to 3 of them per run.
* **Under (b), that finding goes away.** Global derating goes over on 0
  of them in every run. Per-axis derating still goes over on 0 to 2,
  worst 1.582x.

## Checked every 0.1 ms

(b-fine) decides nothing, but it shows something about (b):

* **The plugin is the same under both.** On the test set, its worst
  under (b-fine) is 0.9992x at 7 kg and 1.0000x at 0 kg, with 0 over. That is expected,
  because its controller recheck probes every 0.1 ms.
* **TOTG is not.** Under (b-fine):
  * global derating goes over on up to 2 of 60 test queries, where (b)
    finds at most 1;
  * on the replanned tuning set it goes over on up to 1, worst 1.229x,
    where (b) finds none;
  * in replanned run 4, stock TOTG's worst is 8.26x under (b-fine),
    against 4.78x under (b).

  So a 1 ms check understates how far over a TOTG output goes.
* **Where TOTG's spikes seem to be.** Take the queries where (b-fine)
  exceeds (b) by more than 2 % for a TOTG method: 67 of 1,800
  query-method pairs. Their last segment is a median 1.57 ms long,
  and under 1 ms in 46 % of them. For the other pairs it is a median
  9.88 ms, and under 1 ms in 3 %. TOTG resamples every 20 ms, and the
  remainder becomes the last segment. A quintic forced through
  mismatched end accelerations over a millisecond or less swings
  hard. This is an association: I have not located the spikes inside
  those segments.

## Deviations

* **A correction to the pre-registration**, in `55e746a`, before the
  harness existed. "What is known" had quoted stock TOTG's worst under
  (b) at 7 kg as starting at 3.606x. That was the 20 ms column; the (b)
  figure is 4.434x. Nothing else was changed.
* **Planning differs between runs**, as in every earlier experiment. So
  TOTG's numbers here are not the followup experiments' numbers for
  the same run index. They are in the same ranges.
* **Otherwise none.** No query failed to plan, and no method refused a
  path.

## Not verified

* That the TOTG spikes under (b-fine) are in the short last segment.
* A real controller. Everything here is the controller's interpolation
  code, called offline.
