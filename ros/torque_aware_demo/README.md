# torque_aware_demo

A MoveIt 2 configuration and a runnable demonstration. Nothing here is
needed to use the library or the ROS wrapper; it exists to answer one
question with something you can run:

**What does MoveIt's own time parameterization do with a 7 kg payload,
and what does this one do instead?**

The short answer, measured on sixty planned paths:

| | MoveIt TOTG | torque-aware |
| --- | --- | --- |
| trajectories asking more than an axis can deliver, at 7 kg | **58 of 60** | 2 of 60 |
| worst case | **4.1x the limit** | 1.003x the limit |
| those cases handed on to a controller | **all 58** | none: the response is failed |
| median duration, relative to TOTG | 1.00 | 1.05 – 1.11 |

MoveIt is not doing anything wrong. TOTG is time-optimal under velocity
and acceleration limits, and it is given exactly the same ones. It has
no model of the arm's dynamics, so it cannot know that holding 7 kg at
full extension costs axis 2 most of its torque before the arm has moved
at all.

![single_box](results/torque_utilization_single_box.png)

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
measurement run and committed. On the recorded run they are:

| scene | trial | TOTG | ours | peak torque, TOTG | peak torque, ours |
| --- | --- | --- | --- | --- | --- |
| single_box | 9 | 1.362 s | 1.399 s | **179%** | 99.8% |
| large_box | 6 | 0.911 s | 1.002 s | **239%** | 97.9% |
| narrow_passage | 9 | 0.830 s | 0.903 s | **214%** | 99.9% |

Unloaded, on the same three paths, the two agree to within a few
percent of limit (55.0 against 41.2, 87.6 against 83.5, 87.5 against
84.5) and the durations differ by 2 to 5%. That is the sanity check:
an empty arm leaves a dynamics model much less to find.

### Why they are committed rather than recomputed

**This measurement does not repeat exactly, and the reason is worth
stating rather than hiding.** `ompl::RNG::setSeed` is called before
anything else and it does work — two runs draw the same first random
number — but MoveIt's planning on top of it is not reproducible from
that seed alone. Measured over two runs of the whole sixty-query sweep
on the same seed:

* 28 of 60 paths came out with the same number of waypoints;
* the median trajectory duration moved by 5.2%, the worst by 235%;
* the rule picked the same query in one scene of three.

What does not move is the conclusion. Across every run made of this
sweep, the stock timing was over an actuator limit on 58 of 60 paths
and the torque-aware timing on 0 to 5 -- never by more than 5%, and
always refused when it happened.

Most of this is MoveIt's path simplification pass, which is handed a
wall-clock budget and so does more shortening on an idle machine than a
busy one. Turning it off (`simplify_solutions: false`) does not fix it
either — 27 of 60 identical, so the planner itself contributes. It is
left on, because it is what a stock MoveIt does and that is what this
compares against.

What this costs: a reader cannot rerun the tool and expect the same
three queries. What it does not cost: the comparison itself. Both
methods are always handed the **same** path within a run, so every row
of the table is an apples-to-apples pair, and the conclusion — 58 of 60
over the limit, worst case 4.1x — is stable across every run made of
it.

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
and `max_acceleration_scaling_factor` are 1.0 in every request. (A
limitation worth knowing: the torque-aware adapter currently ignores
those scaling factors. At 1.0 it makes no difference; at anything else
it would.)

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
   and nothing loads. This is why stage 3 could not show anything.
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
results/                           the recorded run: tables, curves, PNGs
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
payloads each, twelve executed motions, the adapter invoked on eleven
plans (the twelfth is the one it retried). The launch brings itself
down when the driver is finished.

Two things that run showed up and are worth naming.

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
would be visible. The recorded run needed one retry in twelve motions.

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
* The torque-aware adapter ignores the request's velocity and
  acceleration scaling factors.
* The arm is simulated by `mock_components`, which reports back exactly
  what it was commanded. Nothing here says anything about how a real
  iiwa would track these trajectories, and nothing here is a safety
  argument about a real cell.
