# torque_aware_demo

A MoveIt 2 configuration and a runnable demonstration. Nothing here is
needed to use the library or the ROS wrapper; it exists to answer one
question with something you can run:

**What does MoveIt's own time parameterization do with a 7 kg payload,
and what does this one do instead?**

The short answer, from five runs of a sixty-path sweep -- 300 planned
paths, each timed both ways:

| | MoveIt TOTG | torque-aware |
| --- | --- | --- |
| trajectories asking more than an axis can deliver, at 7 kg | **289 of 300** | 0 of 300 |
| worst case | **4.9x the limit** | 0.9998x the limit |
| median duration, relative to TOTG, per run | 1.00 | 1.08 – 1.10 |

The run-by-run table is under "It does not repeat exactly", below.

MoveIt is not doing anything wrong. TOTG is time-optimal under velocity
and acceleration limits, and it is given exactly the same ones. It has
no model of the arm's dynamics, so it cannot know that holding 7 kg at
full extension costs axis 2 most of its torque before the arm has moved
at all.

![single_box](results/torque_utilization_single_box.png)

The curves are the motion `joint_trajectory_controller` executes from
each timing, every 1 ms, on a later plan of the same query than the
tables below; see
[docs/results.md](../../docs/results.md#full-torque-curves).

And the same thing moving, through a real `move_group`:

![the demo running](results/rviz_demo.gif)

Three scenes in turn, each driven first unloaded and then carrying
7 kg, recorded off the screen at 1.6x speed. The payload changes
between the two passes as a parameter on the running `move_group` --
nothing is restarted, reloaded or relaunched.

## The two things to run

```bash
# the measurement: times every recorded query both ways, writes the
# tables and the plot data. No robot, no RViz.
ros2 launch torque_aware_demo compare.launch.py output_dir:=/tmp/out
python3 scripts/plot_torque_utilization.py /tmp/out

# the demonstration: move_group, OMPL RRTConnect, this plugin, the
# recorded scenes, mock hardware, RViz.
ros2 launch torque_aware_demo demo.launch.py run:=true
```

## How the demo query was chosen

Picking the query that makes a method look good is the easiest way to
publish a misleading figure, so the rule was fixed before the figure
was drawn:

> For each scene, take the twenty **challenging** goals the prototype
> recorded. Plan each one. Time the planned path both ways at **7 kg**.
> Take the difference, `ours - TOTG`. Find the **median** of those
> twenty differences, and show the query whose difference is closest to
> it. An even count has no middle element; the lower of the two middles
> is used.

So the query on screen is the typical one, by construction, not the
best or the worst. The whole table it was chosen from is committed as
`results/comparison.csv` — sixty rows, every query, both durations,
both peak utilizations — so the choice can be checked against the
distribution rather than taken on trust.

The chosen queries are in `config/demo_queries.yaml`, written by the
measurement run and committed. The recorded run in `results/` is the
first of the five below -- the first, not the best-looking. On it:

| scene | trial | TOTG | ours | peak torque, TOTG | peak torque, ours |
| --- | --- | --- | --- | --- | --- |
| single_box | 7 | 0.702 s | 0.740 s | **197%** | 99.9% |
| large_box | 4 | 1.331 s | 1.434 s | **141%** | 96.4% |
| narrow_passage | 15 | 1.689 s | 1.796 s | **224%** | 97.3% |

Unloaded, on the same three paths, neither comes near a limit: peaks of
93.7 against 92.9%, 39.9 against 36.7% and 73.2 against 82.6% (TOTG
first), with ours 0.4 to 8% slower. That is what an empty arm should
look like.

One thing in those numbers looks wrong and is not new: on large_box
ours is slightly *slower* unloaded (1.441 s) than loaded (1.434 s). The
solver's own answers are in the expected order -- 1.373 s unloaded,
1.390 s loaded -- and the rescaling after it, which is the prototype's
and is kept for alignment, stretched the first by 4.9% and the second
by 3.2%. A looser torque constraint lets the solver press harder on
acceleration, and the rescaler then charges more for the spline peaks
between its gridpoints. The final duration is therefore not monotone
in the payload, by a fraction of a percent.

### It does not repeat exactly

**This measurement does not repeat exactly, and the reason is worth
stating rather than hiding.** `ompl::RNG::setSeed` is called before
anything else and it does work — two runs draw the same first random
number — but MoveIt's planning on top of it is not reproducible from
that seed alone. Measured over two runs of the whole sixty-query sweep
on the same seed:

* 28 of 60 paths came out with the same number of waypoints;
* the median trajectory duration moved by 5.2%, the worst by 235%;
* the rule picked the same query in one scene of three.

Most of this is MoveIt's path simplification pass, which is handed a
wall-clock budget and so does more shortening on an idle machine than a
busy one. Turning it off (`simplify_solutions: false`) does not fix it
either — 27 of 60 identical, so the planner itself contributes. It is
left on, because it is what a stock MoveIt does and that is what this
compares against.

What this costs: a reader cannot rerun the tool and expect the same
three queries. What it does not cost is the comparison. Both methods
are always handed the **same** path within a run, so every row is a
like-for-like pair; and the conclusion holds in every run, which is a
claim that needs a table rather than an adjective. Five runs of the
same command, same seed, same configuration, one after another
(`results/sweep/run_1.csv` to `run_5.csv`, sixty rows each):

| run | TOTG over the limit | TOTG worst | ours over the limit | ours worst | ours refused | median ours / TOTG |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 58 of 60 | 4.115x | 0 of 60 | 0.9998x | 0 | 1.099 |
| 2 | 58 of 60 | 4.115x | 0 of 60 | 0.9992x | 0 | 1.086 |
| 3 | 58 of 60 | 4.377x | 0 of 60 | 0.9992x | 0 | 1.089 |
| 4 | 58 of 60 | 4.215x | 0 of 60 | 0.9992x | 0 | 1.097 |
| 5 | 57 of 60 | 4.932x | 0 of 60 | 0.9996x | 0 | 1.077 |

Per scene the median ratio ranged 1.039 – 1.053 on single_box, 1.083 –
1.111 on large_box and 1.091 – 1.106 on narrow_passage. The query the
rule picked was the same in all five runs only on single_box, and even
there not every time (trial 7 in four runs, 9 in one).

"Over the limit" is not the adapter grading itself: each finished
trajectory is read back out of the `RobotTrajectory` MoveIt would
execute and run through inverse dynamics again, independently, at the
same payload.

## Why the comparison is fair

Three things had to be equal, and each of them was a way to get this
wrong.

**The same limits.** Both are given the KUKA published per-axis
velocities and 60 rad/s², read out of `test/golden/manifest.json` at
build time and written into two places that have to agree:
`config/joint_limits.yaml`, which MoveIt reads into the robot model and
TOTG works from, and the URDF's own `<limit>` elements.

| axis | A1 | A2 | A3 | A4 | A5 | A6 | A7 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| velocity (rad/s) | 1.710 | 1.710 | 1.745 | 2.269 | 2.443 | 3.142 | 3.142 |
| acceleration (rad/s²) | 60 | 60 | 60 | 60 | 60 | 60 | 60 |
| torque (Nm) | 176 | 176 | 110 | 110 | 110 | 40 | 40 |

The torque column is the one TOTG has no use for. That is the point.

Both are also asked for the full limits: `max_velocity_scaling_factor`
and `max_acceleration_scaling_factor` are 1.0 in every request. Both
adapters honour other values; see "Scaling factors" below.

**The same path.** The pipeline the measurement plans with has *no*
time parameterization in it at all (`config/ompl_raw.yaml`). The
planned path is then handed to both adapters, each working on its own
deep copy. Planning twice — once through each pipeline — would compare
two different paths out of a randomised planner and report the
difference as a property of the method.

**The same sampling.** TOTG resamples its output at `resample_dt` and
this library at `sample_period_s`; both are 0.02 s. This one was
briefly wrong and is a good trap: the stock adapter declares its
parameters under a second `totg.` level *inside* whatever namespace it
is given, so initializing it in a namespace called `totg` asks for
`totg.totg.resample_dt`, finds nothing, and silently keeps its 0.1 s
default. Its curve then came out sampled five times more coarsely than
ours, which understates its peak. It is initialized in a namespace
called `stock` for that reason.

## Changing the payload without restarting

The payload is a ROS parameter with a callback behind it, on both entry
points. While the demo is running:

```bash
ros2 param set /move_group ompl.payload_kg 7.0
```

and the next plan is timed for the loaded arm. A negative or
non-finite value is refused and the old payload stays in force, which
is the safe direction: a rejected change must never leave the arm
certified against a load nobody asked for.

Models are cached per payload, keyed to the gram, so alternating
between 0 and 7 kg costs one model build each and nothing after that.

## The torque recheck

TOPP-RA enforces the torque constraint at its own gridpoints. The
rescaling after it -- the prototype's, kept for alignment -- stretches
time until the samples actually returned respect the velocity and
acceleration limits, and does not look at torque again. A sample that
falls between two gridpoints can come out over.

So the plugin checks torque once more, on the samples it is about to
hand back, and if an axis is over it slows the whole trajectory down
and checks again (`torque_recheck`, default on;
`torque_recheck_max_iterations`, default 8). The step is solved rather
than guessed. Under a time scale *s* the path does not move, so gravity
does not either, while inertia and the Coriolis terms -- both quadratic
in the time derivative -- divide by *s*²:

    tau(s) = g + (tau - g) / s^2

which gives the *s* that puts the worst sample exactly on its limit.
Resampling moves the samples, so another pass is sometimes needed.

That same equation is why it cannot rescue everything, and must not
look as if it can. If gravity alone takes an axis past its limit
somewhere on the path, no *s* exists; the plugin says so and fails the
response, without iterating.

In the library the recheck is **off** by default, and the alignment
tests against the prototype are unchanged: the prototype does not do
it, and those tests compare durations to 1e-4.

What it costs, measured on the same paths by running the plugin a
second time with it off (the `plain_*` columns of the sweep CSVs):

| run | over without it | worst without it | lengthened | median lengthening | largest | shortened |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | 4 of 60 | 1.088x | 4 | 1.88% | 4.63% | 0 |
| 2 | 2 of 60 | 1.011x | 2 | 0.72% | 1.06% | 0 |
| 3 | 3 of 60 | 1.011x | 3 | 0.39% | 0.74% | 0 |
| 4 | 6 of 60 | 1.018x | 6 | 0.33% | 0.95% | 0 |
| 5 | 4 of 60 | 1.032x | 4 | 1.14% | 3.79% | 0 |

It touches only the paths that were over -- 19 of 300 -- and leaves
the other 281 bit-for-bit as they were. Without it those 19 would
have been refused; with it they are delivered, at most 4.6% slower.

## Scaling factors

`max_velocity_scaling_factor` and `max_acceleration_scaling_factor` on
the request scale the velocity and acceleration limits the plugin
times with, as they do for MoveIt's own adapters. `MoveGroupInterface`
sets them from `setMaxVelocityScalingFactor` and
`setMaxAccelerationScalingFactor`.

They do not scale the torque limits. Those are the hardware's, not a
caller's to relax, and because they are left alone a slower request is
never harder to certify than a faster one -- which is tested.

A factor outside (0, 1] is a mistake in the request. As MoveIt's stock
adapters do, the plugin warns and uses 1.0 rather than refusing the
plan.

## What the plugin checks, and what it leaves to MoveIt

**Torque, and only torque.** Collisions are checked by MoveIt's own
`ValidateSolution` adapter, which comes after this one in
`config/ompl_planning.yaml` and checks every waypoint of the timed
trajectory against the live planning scene. The grazes seen in live
runs made while this was being set up (see "The live run") were caught
by it, not by this plugin; the recorded run had none.

The core library also has a trajectory-level collision recheck -- the
prototype's, aligned against its PyBullet results -- and it is
deliberately not offered here. It works on its own description of the
scene: boxes and convex hulls, built from a file. A `move_group`'s
scene is whatever was published to it, including meshes and octomaps
the library cannot represent. Running both would put two descriptions
of the same cell in the pipeline, able to disagree, with no way to say
which one was right. MoveIt's is the one the rest of the system
believes, so it is the one that checks.

What that leaves: `ValidateSolution` checks the waypoints, which are
20 ms apart, and not the motion between them. OMPL checked the path
much more finely before timing, but the timed trajectory follows a
spline through that path rather than the straight segments OMPL
checked. A finer check between samples, done against MoveIt's own
scene rather than the library's, would close that gap. It is not done
here, and is the first item in the repository's
`docs/future_work.md`.

## The scene

The three scenes are the prototype's, read out of
`test/golden/scene.json` **at build time** by
`cmake/generate_demo_inputs.cmake` — not typed in here. A box whose
size had drifted from the recorded scene would not show up as an error;
it would show up as a difference between the two methods, which is the
one thing being measured.

| scene | obstacles |
| --- | --- |
| single_box | one, 0.25 x 0.25 x 0.70 m at (0.45, 0.20, 0.35) |
| large_box | one, 0.40 x 0.32 x 1.00 m at (0.45, 0.32, 0.42) |
| narrow_passage | two, 0.20 x 0.28 x 0.90 m at (0.45, ±0.35, 0.40) |

The floor is the one thing not copied verbatim. pybullet_data's
`plane.urdf` is a box 200 m on a side centred 5 m down, so its top face
is the floor at z = 0; handing that to RViz would put the camera inside
it. The demo uses a 4 m box with its top face at the same height. The
arm reaches 0.8 m from a base at the origin, so no motion it can make
tells the two apart, and `test_demo_inputs` asserts the two top faces
agree. As in the prototype, the floor is exempted from collision
against the base link, which stands on it.

## The URDF

`models/kuka_iiwa/model.urdf` here is generated at build time from the
library's copy, with three changes and no others:

1. **`package://` mesh URIs.** PyBullet resolves `meshes/link_0.stl`
   against the directory the URDF came from. MoveIt and RViz resolve
   URIs, so a bare relative path becomes a URL whose host is `meshes`,
   and nothing loads.
2. **The real velocity and effort limits** in place of the
   placeholders. pybullet_data's URDF gives all seven joints 10 rad/s
   and 300 Nm. Leaving that would hand TOTG a velocity limit nearly six
   times too generous on axis 1, and the comparison would be measuring
   the placeholder rather than the method.
3. **A `ros2_control` block** for `mock_components/GenericSystem`,
   starting at the prototype's start configuration.

The library's own copy is left exactly as pybullet_data published it:
that is what the golden data was recorded against.

## What is in the box

```
cmake/generate_demo_inputs.cmake   reads test/golden -> urdf, limits, scenes, queries
config/ompl_planning.yaml          the demo pipeline: RRTConnect + this plugin
config/ompl_raw.yaml               the measurement pipeline: RRTConnect, no timing
config/kinematics.yaml             KDL
config/moveit_controllers.yaml     FollowJointTrajectory -> manipulator_controller
config/ros2_controllers.yaml       joint trajectory controller on mock hardware
config/demo_queries.yaml           GENERATED by the measurement; committed
src/compare_time_parameterization  the measurement
src/run_demo                       drives the live move_group
scripts/plot_torque_utilization.py the figures
scripts/plot_headline.py           the README's figure, light and dark
results/                           the recorded run (run 1): tables, and its
                                   curves at the samples
results/curves_executed/           the figures' data: a later plan of the same
                                   queries, judged as the controller executes it,
                                   with the paths recorded
results/torque_and_speed/          the README's two results tables: five test
                                   runs, five replans of the tuning set
results/sweep/run_1..5.csv         all five sweeps, sixty rows each
results/move_group_run.log         the recorded live run, every node's output
results/rviz_demo.gif              the recording above
```

## The live run

`demo.launch.py run:=true` is the whole chain in one process tree:
`robot_state_publisher`, `ros2_control_node` with
`mock_components/GenericSystem`, `joint_state_broadcaster` and
`joint_trajectory_controller` spawned in that order, `move_group` with
OMPL RRTConnect and this plugin in its response pipeline, RViz, and a
driver that adds each scene to the planning scene, sets the payload on
the running `move_group`, and plans and executes.

The recorded run is in `results/move_group_run.log`: three scenes, two
payloads each, twelve requests to `move_group`, eleven of which needed
a plan -- the first is a move to the start pose with the arm already
standing there, since the mock hardware starts at that configuration,
and `move_group` completes it without planning. The adapter ran on all
eleven, with the torque recheck on; none of them came out over a
limit, so it had nothing to do. No retries were needed. The launch
brings itself down when the driver is finished.

Two things the first live runs showed up are worth naming.

**MoveIt validates the retimed trajectory more finely than the planner
checked the path.** OMPL checks motion segments at
`longest_valid_segment_fraction` of the state space's extent; the
response adapters then resample at 20 ms, and `ValidateSolution`
checks every one of those samples. A path that grazes an obstacle can
pass the first and fail the second, which arrives as
`INVALID_MOTION_PLAN` on a plan the time parameterization had already
reported as fine. That is MoveIt catching something, not breaking: the
fraction here is 0.002, and the driver plans again rather than
stopping, logging each retry so a scene that needs one every time
would be visible. The recorded run needed none; earlier live runs,
made while this was being set up, sometimes needed one.

**`SyncParametersClient` cannot be used from a node you are already
spinning.** It keeps an executor of its own and adds the node to it on
every call, which throws outright. The driver uses the asynchronous
client and waits on the future.

### Recording it

WSLg's Xwayland is rootless, so there is no root window to capture:
`ffmpeg -f x11grab -i :0` and Pillow's `ImageGrab` both come back
black or fail. Capturing the RViz window by id works, including its
OpenGL viewport:

```bash
WID=$(xwininfo -root -tree | grep -i RViz | head -1 | awk '{print $1}')
ffmpeg -f x11grab -draw_mouse 0 -framerate 15 -window_id "$WID" -i :0 out.mp4
```

`-draw_mouse 0` is not optional: the pointer query fails under WSLg and
takes the capture down with it. Even then the xcb connection drops
after 20-25 seconds, so the recording is made in 8-second segments and
concatenated.

## The tests

`colcon test --packages-select torque_aware_demo` runs eight cases over
the generated inputs, all of them checking things that fail silently:
the URDF parses and every `package://` mesh resolves to a file that is
really there; no joint kept a placeholder limit; the mock hardware
starts where the prototype did; every axis has a velocity and an
acceleration limit and none of them is the placeholder; the three
scenes are the recorded ones with the right obstacle counts; the
floor's top face is unchanged; and the sixty queries are the
challenging trials, all leaving from the same configuration.

## What is not covered

* The measurement does not repeat exactly; see above. The live run
  does not either -- it is the same randomised planner -- so the GIF
  and `move_group_run.log` are one run, not a specification.
* The recording carries no captions. The order is the one above:
  single_box, large_box, narrow_passage, each unloaded then at 7 kg.
* The arm is simulated by `mock_components`, which reports back exactly
  what it was commanded. Nothing here says anything about how a real
  iiwa would track these trajectories, and nothing here is a safety
  argument about a real cell.
