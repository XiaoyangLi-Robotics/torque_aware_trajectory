# Results: TOTG with derated acceleration

[Back to the README](../README.md)

The experiment pre-registered in
[derating_preregistration.md](derating_preregistration.md), committed
on its own (`27b72a9`) before the test queries existed. That file has
not been edited since. Everything below comes from the runs committed
under `ros/torque_aware_demo/results/derating/`.

## Outcome

| hypothesis | decision rule (pre-registered) | runs in which it held | verdict |
| --- | --- | --- | --- |
| H1 | 7 kg: plugin 0 over, and median plugin / TOTG-global duration < 1 | 5 of 5 (medians 0.793 to 0.817) | **holds** |
| H2 | 0 kg: median TOTG-global / plugin duration >= 1.10 | 5 of 5 (medians 1.280 to 1.313) | **holds** |
| H3 | plugin 0 over at 0 and 7 kg in all runs, and TOTG-global over at 7 kg in at least one | plugin 0 over in 5 of 5; TOTG-global over in 5 of 5 (1 to 3 queries, worst 1.195x) | **holds** |

There is one caveat on H3, which an exploratory check below exposes.
TOTG-global's violations on the test set are not caused only by the
queries being new. The same coefficient also goes over on the
**tuning** queries once they are planned again.

## Tuning

There was one tuning run on the 60 recorded challenging queries, all of
them planned, judged at 7 kg (`coefficients.yaml`, `tuning_trace.csv`,
`tune.log`).

* **Global factor:** `k = 0.13695`, by bisection.
  * The diagnostic scan agrees with the bisection. `f(0.10) = 0` and
    `f(0.15) = 2`, and `f` never returns to 0 above its first
    violation.
  * `f` is not monotone above that point: 38 at 0.35 against 37 at
    0.40, and 58 at 0.95 against 57 at 1.00.
* **Per-axis factors:** `[0.1370, 0.1646, 0.1459, 1, 0.1518, 0.1746, 0.1442]`.
  * Coordinate ascent stopped after pass 3, which moved nothing.
  * Axis 4 never binds.
  * With every factor set to `k`, the direct TOTG call reproduced the
    stock adapter's durations exactly: largest difference 0 s.

## Test set

The test set is 60 new challenging queries from the prototype's own
`find_challenging_goal` at `90affea`, trial seed 20261212 + trial
(`tools/generate_test_queries.py`, `config/test_queries.yaml`).

* **Check of the generator:** called the same way with seed 0, it
  reproduced all 60 recorded tuning goals exactly.
* **Coverage:** none missing; at most 29 draws for any query.
* **Determinism:** a second generation was byte-identical.

## Test runs

There were five runs, OMPL seed 20261212. Each planned all 60 queries,
and no method refused any. Ratios are medians over the 60 queries of
each method's duration divided by stock TOTG's on the same path. The
full tables, with refusals, are in `results/derating/test/summary.md`.

**7 kg**

| run | TOTG over / worst | TOTG-global over / worst / ratio | TOTG-per-axis over / worst / ratio | plugin over / worst / ratio |
| --- | --- | --- | --- | --- |
| 1 | 60 / 4.177x | 2 / 1.012x / 1.344 | 4 / 1.092x / 1.303 | 0 / 0.9993x / 1.083 |
| 2 | 60 / 5.051x | 2 / 1.159x / 1.335 | 4 / 1.299x / 1.306 | 0 / 0.9992x / 1.082 |
| 3 | 60 / 4.976x | 3 / 1.195x / 1.319 | 8 / 1.303x / 1.284 | 0 / 0.9989x / 1.088 |
| 4 | 60 / 3.602x | 1 / 1.052x / 1.342 | 3 / 1.192x / 1.300 | 0 / 0.9992x / 1.074 |
| 5 | 60 / 4.227x | 1 / 1.067x / 1.319 | 2 / 1.107x / 1.292 | 0 / 0.9997x / 1.074 |

**0 kg** (the derated timings are the same as at 7 kg: TOTG does not
see the payload)

| run | TOTG over / worst | TOTG-global over / worst / ratio | TOTG-per-axis over / worst / ratio | plugin over / worst / ratio |
| --- | --- | --- | --- | --- |
| 1 | 21 / 1.511x | 0 / 0.447x / 1.344 | 0 / 0.479x / 1.303 | 0 / 0.9980x / 1.033 |
| 2 | 12 / 1.676x | 0 / 0.440x / 1.335 | 0 / 0.484x / 1.306 | 0 / 0.9997x / 1.038 |
| 3 | 22 / 1.632x | 0 / 0.479x / 1.319 | 0 / 0.516x / 1.284 | 0 / 0.9980x / 1.029 |
| 4 | 16 / 1.369x | 0 / 0.442x / 1.342 | 0 / 0.462x / 1.300 | 0 / 0.9980x / 1.038 |
| 5 | 20 / 1.435x | 0 / 0.450x / 1.319 | 0 / 0.468x / 1.292 | 0 / 0.9980x / 1.034 |

**What the derated baselines cost.** The global factor slows TOTG down
by only 1.32x to 1.34x, although it cuts acceleration to 14 %. Most of
each path is limited by velocity, which was not derated. The plugin is
still about 20 % shorter at 7 kg. Unloaded, TOTG-global uses under half
of any axis's torque and takes about 30 % longer than the plugin.

**Per-axis derating (exploratory).** It is 3 % faster than global and
goes over more often on the test set: 2 to 8 queries per run, against
1 to 3. Seven fitted factors overfit the tuning paths more than one
does.

**Which queries go over.** For TOTG-global, `narrow_passage` trial 15
is over in all five runs. The others change from run to run:
`single_box` 15, 12; `narrow_passage` 3, 9. So whether a query
violates depends on the path the planner happened to return, not only
on the query.

## Exploratory, not pre-registered: the tuning set, replanned

To separate "new query" from "new path", the five test runs were
repeated on the **tuning** queries. Each run planned them afresh, with
the frozen coefficients (`results/derating/tuning_replanned/`). This is
an addition for interpretation. It decides nothing above. The H lines
the summary script prints for it are not hypothesis tests.

| run | TOTG over at 7 kg | TOTG-global over at 7 kg | TOTG-per-axis over at 7 kg | plugin over, 0 / 7 kg |
| --- | --- | --- | --- | --- |
| 1 | 58 of 60 | 3 (worst 1.048x) | 4 | 0 / 0 |
| 2 | 58 of 60 | 1 (1.133x) | 2 | 0 / 0 |
| 3 | 58 of 60 | 0 | 1 | 0 / 0 |
| 4 | 58 of 60 | 3 (1.066x) | 5 | 0 / 0 |
| 5 | 58 of 60 | 1 (1.087x) | 5 | 0 / 0 |

The coefficient that was exactly clean on the tuning paths goes over on
the same 60 queries in 4 of 5 replans. So H3's outcome holds as stated,
but the explanation "unseen queries" is not isolated. Planner variation
alone is enough to break a coefficient fitted to the limit. The plugin
checks each path it is given and was over on none.

## Deviations from the pre-registration

None in procedure. Points the pre-registration left open, recorded
here:

* **Refused timings.** A TOTG refusal during tuning would have counted
  against a factor, like a violation. None occurred.
* **The exploratory replan.** It needed one addition to the launch
  file, a `queries` override. The tool itself is unchanged.
* **Logs.** The per-run logs of the test runs are not committed, only
  their CSVs. The tuning log is committed.
