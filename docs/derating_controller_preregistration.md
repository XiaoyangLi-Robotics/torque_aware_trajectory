# Pre-registration: the derating comparison, judged on what the controller executes

[Back to the README](../README.md)

Written on 2026-12-13, against commit `06f155f`. That is before any
derated TOTG timing has been judged under the controller's
interpolation, and before the harness that will do it exists. It is
committed on its own. Once committed it is not edited: the results go
in a separate file. Anything the experiment forces me to do differently
from what is written here is reported there as a deviation.

It repeats [the first derating comparison](derating_preregistration.md)
with one change: what "over the limit" means.

## Why

The first comparison judged every method at the samples it returned,
every 20 ms. A controller does not stop at those samples: between them,
`joint_trajectory_controller` runs a quintic through each pair of
waypoints, and that quintic can swing well past both ends. See
[followup_results.md](followup_results.md). A method that is inside the
limits at its samples can be far outside them in the motion the arm
actually makes. Since the 2026-12-13 change, the plugin certifies that
motion. TOTG, with or without derating, does not. So the comparison is
redone under the check that matches the controller. The derating
factors are tuned again under that check, because factors tuned at
the samples were tuned to the wrong target.

## What is known when this is written

On the **tuning set**, the 60 recorded challenging queries:

* **First comparison:** everything in
  [derating_results.md](derating_results.md), all of it judged at the
  samples. The factors tuned there were global k = 0.13695 and per-axis
  [0.1370, 0.1646, 0.1459, 1, 0.1518, 0.1746, 0.1442].
* **Not known:** how stock or derated TOTG fares there under the
  controller's interpolation.

On the **test set**, the 60 held-out queries:

* **The plugin, as shipped now:** from
  [followup_results.md, section 5](followup_results.md#5-the-plugin-certifies-what-the-controller-executes),
  five runs, it is over the limit under the check below on 0 of 60 at
  0 kg and at 7 kg. Its median duration over stock TOTG's is 1.041 to
  1.051 at 0 kg and 1.125 to 1.146 at 7 kg.
* **Stock TOTG** under the same check, from section 1 of that file: at
  7 kg it is over on 59 to 60 of 60, worst 4.434x to 6.706x. At 0 kg it
  is over on 21 to 32 of 60.
* **Not known:** TOTG with any derating, under this check, on the test
  set.

So H1(a) and H3(a) below restate a result already measured for the
plugin. They are kept so the decision rules stay those of the first
comparison. What is new is everything about derated TOTG.

## "Over the limit", from now on

**The check, called (b).** Take each method's output trajectory as
delivered: its waypoints with position, velocity and acceleration.
Evaluate `joint_trajectory_controller`'s own compiled
`Trajectory::interpolate_between_points`, release 4.43.1, which fits
the quintic. Do this every 1 ms from the start, and at every waypoint's
own time. Times are held as integer nanoseconds, as in
`followup_experiments`.

**Over the limit** means some probe asks some axis for more than its
published torque at the payload in question, with tolerance 0. "Worst"
is the largest required torque as a multiple of the axis's limit.

**Recorded too, but not used to decide anything:**

* the same check every 0.1 ms, called (b-fine);
* the check at the delivered samples only, the first comparison's
  definition, so the two comparisons can be put side by side.

## The hypotheses

They are those of the first comparison, in the words they were given
in, with (b) in place of the samples:

* **H1**：在测试集上，满足"0 超限"前提时，本插件的中位时长比全局降额 TOTG 更短。
* **H2**：为 7 kg 调好的降额系数用在 0 kg 上时，比本插件明显更慢。
* **H3**：在没见过的测试查询上，全局降额 TOTG 可能出现超限，本插件依然 0 超限。

How each is decided:

* **H1** holds if, in **every one** of the five test runs, at 7 kg, both
  of these hold:
  * (a) the plugin is over the limit under (b) on 0 test queries;
  * (b) the median, over the planned test queries, of
    `duration(plugin) / duration(TOTG-global)` on the same path is
    below 1.

  A run that fails (a) counts as H1 failing in that run. If TOTG-global
  is itself over the limit on a query, its duration still enters the
  median.
* **H2** holds if, in every run, at 0 kg, the median over the planned
  test queries of `duration(TOTG-global) / duration(plugin)` is at
  least **1.10**.
* **H3** holds if both of these hold:
  * (a) the plugin is over the limit under (b) on 0 test queries at
    0 kg and at 7 kg, in all five runs;
  * (b) TOTG-global is over the limit under (b) on at least one test
    query at 7 kg, in at least one run.

  If (a) holds and (b) does not, the result is stated as "H3 not
  supported: the coefficient transferred to the unseen queries without
  a violation", not as a success.

**New here: a refusal counts against the plugin.** A plugin output
whose planning response is marked failed counts as over the limit for
H1(a) and H3(a). It never happened in the first comparison, but the
plugin can now refuse for a new reason, a controller motion that no
stretch fixes.

A hypothesis that holds in some runs and not others is reported as not
holding, with the count of runs in which it held. Per-axis derating is
exploratory, as before.

## Queries, planning and methods

These are unchanged from the first comparison:

* the tuning set and the test set: the same files, `queries.yaml` and
  `test_queries.yaml`;
* planning: raw OMPL RRTConnect, OMPL seed 20261212, one attempt, 5 s,
  shortcutting on;
* the methods TOTG, TOTG-global and TOTG-per-axis, with the same
  settings.

The plugin is the one at the commit the runs are made from, as
shipped: the waypoint torque recheck on, and the controller recheck
on, probing every 0.1 ms.

## Tuning

* **Procedure:** the same as the first comparison, word for word,
  except that `f(k)` counts tuning queries over the limit **under
  (b)** at 7 kg. That covers the bisection for global `k`, the
  0.05-step diagnostic scan, the check that per-axis TOTG at a uniform
  `k` reproduces the stock adapter, and the coordinate ascent for the
  per-axis factors.
* **Separate:** tuning is done once, in a separate run, on the tuning
  set only.
* **Frozen:** the coefficients are written to a file at full precision
  and committed before the first test run.

## Runs

* **Test runs:** five, each with OMPL seed 20261212. Each plans every
  test query once and times it with all four methods. Each method is
  judged at 0 kg and at 7 kg, under (b), (b-fine) and at the samples.
* **What is reported, per run and per payload, for each method:**
  queries over the limit, worst multiple, and the median over planned
  queries of its duration divided by TOTG's on the same path.
* **Planning failures:** a query that fails to plan in a run is left
  out of that run for every method, and counted.
* **Medians:** of an even count, the mean of the two middle values.
* **No averaging:** all five runs are listed.

The tuning set is also replanned five times and timed the same way,
with the frozen factors. As in the first comparison, this is
exploratory: it decides nothing. Its stock-TOTG and plugin columns are
the tuning set's numbers under (b), which is what the README's first
results table will show once that table is updated.

The README is updated only after the results are in.

## Correction, before any run

*Added 2026-12-13, in a commit of its own, before the harness existed
and before anything was run.*

As first committed, "What is known" gave stock TOTG's worst under (b)
at 7 kg on the test set as 3.606x to 6.706x. The 3.606x was the 20 ms
column of that table, not the (b) column. The (b) range is 4.434x to
6.706x, and the text above now says so. Nothing else was changed.
