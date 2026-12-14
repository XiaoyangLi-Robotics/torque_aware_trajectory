# Results inside MoveIt

[Back to the README](../README.md)

`ros/torque_aware_demo` runs the whole thing:

* `move_group`;
* MoveIt's own OMPL RRTConnect;
* the three scenes the prototype used;
* `ros2_control` mock hardware;
* RViz.

The planner is untouched. This project does not plan paths, it times
them.

The measurement plans each of the prototype's sixty challenging queries
**once**, with no time parameterization in the pipeline at all. It then
hands that one path to both adapters, under identical settings:

* the same published velocity limits;
* the same 60 rad/s^2 acceleration limit;
* the same 0.02 s output sampling;
* both asked for the full limits.

The only thing the torque-aware adapter is given that the stock one is
not is the arm's dynamics.

MoveIt's planning does not repeat exactly from a seed, so the
measurement does not repeat exactly either. It was therefore run five
times with the same seed, 20261212, and the result is stated per run.
"Over the limit" means some sample asks some axis for more torque than
its published maximum, at a 7 kg payload. "Worst" is the highest
required torque found, as a multiple of that axis's limit.

| run | TOTG over the limit | TOTG worst | ours over the limit | ours worst | median ours / TOTG duration |
| --- | --- | --- | --- | --- | --- |
| 1 | 58 of 60 | 4.115x | 0 of 60 | 0.9998x | 1.099 |
| 2 | 58 of 60 | 4.115x | 0 of 60 | 0.9992x | 1.086 |
| 3 | 58 of 60 | 4.377x | 0 of 60 | 0.9992x | 1.089 |
| 4 | 58 of 60 | 4.215x | 0 of 60 | 0.9992x | 1.097 |
| 5 | 57 of 60 | 4.932x | 0 of 60 | 0.9996x | 1.077 |

All sixty queries were planned in every run. The torque-aware adapter
refused none of them. The per-run CSVs are in
`ros/torque_aware_demo/results/sweep/`.

A selection rule picked one query per scene in run 1: the median case,
not the worst. At 7 kg those three are:

| scene | TOTG duration | ours | peak torque, TOTG | peak torque, ours |
| --- | --- | --- | --- | --- |
| single_box | 0.702 s | 0.740 s | **197%** | 99.9% |
| large_box | 1.331 s | 1.434 s | **141%** | 96.4% |
| narrow_passage | 1.689 s | 1.796 s | **224%** | 97.3% |

These are the queries the GIF in the README drives. It shows three
scenes, each driven unloaded and then carrying 7 kg, through a real
`move_group` with `ros2_control` mock hardware. The payload is a
parameter on the running node, so nothing is restarted between the two
passes. The recorded run of the demo, with every node's output, is in
`ros/torque_aware_demo/results/move_group_run.log`.
`ros/torque_aware_demo/README.md` covers the rest:

* how the queries were chosen;
* why the comparison is fair;
* the unloaded numbers.

## Full torque curves

For each scene's selected query: every axis's torque as a fraction of
its limit, for MoveIt TOTG and the torque-aware plugin, unloaded and at
7 kg. Each curve is the motion `joint_trajectory_controller` executes
from that method's waypoints: its interpolation between them, every
1 ms and at every waypoint, through the library's copy of the
controller's code, which CI checks against the compiled controller.
The peak and the verdict in each panel's title are judged on that
motion. The README shows the `large_box` query at 7 kg only, as the
highest of the seven axes at each instant.

These are the same three queries as the table above, but not the same
paths. MoveIt plans a different path for a query on every run, even
from the same seed, and the paths in that table were not recorded. The
figures were drawn on a fresh plan of each query, with the plugin as it
is now, and those paths are recorded this time, in
`ros/torque_aware_demo/results/curves_executed/path_*.csv`, beside the
curves and the run's log. At 7 kg:

| scene | trial | TOTG duration | ours | peak torque as executed, TOTG | ours | TOTG at its waypoints only |
| --- | --- | --- | --- | --- | --- | --- |
| single_box | 7 | 0.702 s | 0.740 s | **227.2%** | 99.9% | 197.2% |
| large_box | 4 | 1.032 s | 1.159 s | **362.3%** | 99.5% | 320.2% |
| narrow_passage | 15 | 0.839 s | 1.117 s | **302.8%** | 99.6% | 273.7% |

Unloaded, on these plans, TOTG is over the limit as executed on all
three, at 107.7, 132.8 and 106.5%. At its waypoints alone it is over
only on `large_box`, at 105.3%. The plugin peaks at 96.7, 93.5 and
99.8%.

The figures were made with:

```bash
ros2 launch torque_aware_demo compare.launch.py \
  output_dir:=<package>/results/curves_executed \
  curves_queries_yaml:=<package>/results/demo_queries.yaml
python3 scripts/plot_headline.py results/curves_executed large_box --out results
python3 scripts/plot_torque_utilization.py results/curves_executed --out results
```

`curves_queries_yaml` draws the curves for the queries that file
names rather than for the rule's picks on the new plans; the rule
still runs, and the log records that on this run it picked other
trials in all three scenes.

![single_box](../ros/torque_aware_demo/results/torque_utilization_single_box.png)
![large_box](../ros/torque_aware_demo/results/torque_utilization_large_box.png)
![narrow_passage](../ros/torque_aware_demo/results/torque_utilization_narrow_passage.png)

**What the plugin does after TOPP-RA, and why.** TOPP-RA enforces the
torque constraint only at its gridpoints. The rescaling after it
stretches time for velocity and acceleration without looking at torque
again. So a sample landing between two gridpoints can come out over the
limit.

The plugin therefore checks torque once more on the samples it hands
back. If an axis is over, it slows the trajectory down by the amount the
dynamics say is needed, and checks again. This works because a time
scale leaves gravity alone and divides the inertial and Coriolis terms
by its square.

Over the five runs, that step touched 19 of the 300 paths:

* without it, those 19 would have been over by up to 8.8% and refused;
* with it, they were delivered at most 4.6% slower;
* the other 281 were untouched.

The step cannot rescue a path where gravity alone exceeds a limit, since
no speed helps there, and it does not pretend to: that is still a
failure, with its own message.

**What the plugin checks.** Torque, and only torque. Collision is
checked by MoveIt's `ValidateSolution` adapter, which runs after this
one against the live planning scene. The near-miss in an earlier live
run was caught there. The plugin also honours the request's velocity
and acceleration scaling factors. Those scale the kinematic limits and
never the torque ones.
