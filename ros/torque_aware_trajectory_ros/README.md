# torque_aware_trajectory_ros

The ROS 2 and MoveIt 2 wrapper around `torque_aware_trajectory`. Two
entry points, one shared layer, and no arithmetic of its own:

| | |
|---|---|
| `certify_trajectory` service | ask whether an arm can drive a given trajectory, and get a timing that it can |
| `TorqueAwareTimeParameterization` | a MoveIt `PlanningResponseAdapter` that replaces the pipeline's time parameterization |
| `Certification` | what both use: parameters, joint-name matching, and the calls into the library |

The library underneath does not depend on ROS and this package does not
change that. It depends on the library the way it depends on any other
CMake package.

## Building

The library first, installed somewhere this package can find it:

```
source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DCMAKE_INSTALL_PREFIX=$PWD/install
cmake --build build -j --target install
```

Then this package:

```
cd ros
colcon build --cmake-args -DCMAKE_PREFIX_PATH=$PWD/../install
colcon test && colcon test-result --all --verbose
```

## The service

```
ros2 launch torque_aware_trajectory_ros certify_trajectory.launch.py
ros2 service call /certify_trajectory \
  torque_aware_trajectory_ros/srv/CertifyTrajectory "{...}"
```

The launch file's arguments:

| argument | default | |
|---|---|---|
| `urdf` | the library's KUKA model | the arm |
| `limits_yaml` | that arm's limits | torque and velocity limits by joint name |
| `inertia_yaml` | that arm's per-link inertia file | a file, or the word `urdf` for the inertias in the URDF |
| `end_effector_link` | `lbr_iiwa_link_7` | the link the payload is fixed to |
| `payload_kg` | 7.0 | any mass from zero up |
| `payload_offset_m` | `[0.0, 0.0, 0.05]` | the payload's centre of mass in that link's frame |
| `payload_inertia_per_kg_m2` | a point mass | its inertia about that point for each kilogram, `[ixx, iyy, izz, ixy, ixz, iyz]` |
| `controller_recheck` | true | |

The defaults are one arm and one load, the KUKA with the load this
library was aligned with. With any other `urdf`, nothing is started
unless `limits_yaml`, `inertia_yaml` and `payload_kg` are given too, even
if its joints and links have the KUKA's names. An empty arm is
`payload_kg:=0`; any other payload also needs `end_effector_link` and
`payload_offset_m`. The node holds itself to the same rules without the
launch file, and so does a payload that is set or requested while it
runs. A tool that is in the
URDF, fixed to the arm, is part of the arm: its mass counts whether the
inertias come from the URDF or from a file that does not mention it, and
it does not belong in `payload_kg` as well. The library's install location
is recorded when this package is built, since the library lives in a
prefix of its own.

The request is a `JointTrajectory` and a payload mass. What comes back
depends on what went in, and the `message` field always says which:

* **A trajectory with timing** is judged on that timing. That is the
  honest reading of "can the arm do this": the timing is the question,
  not an input to be replaced. If its points carry velocities and
  accelerations, those are used; if not, they are interpolated from the
  positions and the response says so, because the number depends on
  which interpolant was available -- a cubic spline through four points
  or more, a parabola through three, a straight line through two.
  With `controller_recheck` on, the default, it is also judged on what
  `joint_trajectory_controller` would execute from it. That is the
  controller's interpolation between the points, which the controller
  picks from what they carry: a quintic with velocities and
  accelerations, a cubic with velocities, a straight line with
  positions alone. It is probed every 0.1 ms. Nothing is
  differentiated for this, because the controller does not
  differentiate either. A straight line that bends at a point has a
  velocity step there, which no arm can follow, so a trajectory with
  positions alone is never certified: send velocities and
  accelerations with every point, and the quintic through them is
  judged. The move from the arm's state to the first point is not
  judged.
  The times have to increase from point to point. Two points at one
  instant are a jump, which `joint_trajectory_controller` refuses too,
  so such a timing is never certified; a retiming of the path is still
  returned if one was asked for.
* **A path with no timing** -- every point at time zero -- has no
  torque, and nothing is judged. Saying so is more useful than
  inventing a timing and reporting on that. The answer then rests on the
  retiming; with `retime` false as well, nothing was checked, so
  `certified` is false and the message says that.
* **A retiming** is returned unless `retime` is false: the same path,
  timed so the torque and velocity limits hold, sampled at the
  configured period. With `controller_recheck` on, it is slowed down
  further until the controller's quintic between its samples holds both
  too, so the samples can be further apart than the period.
  `certified_retimed` is about both.

A request with a NaN or infinite number in it, the payload included, is
rejected as a whole, and the node does not start on a parameter that is
one. Every comparison with NaN is false, so it would otherwise count as
never over a limit.

Five details worth knowing before reading a response:

**Limits belong to named joints.** They are matched to the robot by
joint name, and the node does not start, and the plugin times nothing,
unless they name exactly the robot's movable joints. Numbers without
names are refused.

**Joints are matched by name, never by position.** MoveIt's group
order, a message's order and the URDF's order are three different
orders. A request that omits a joint the arm has is refused rather than
padded, because a torque computed from a partial configuration is not
the robot's torque. A request that names a joint the model does not have
is refused too, rather than trimmed: a trajectory for the arm and its
gripper together, for instance. Send the arm's joints alone. The plugin
holds a planning group to the same rule.

**Speed is reported alongside torque.** This library computes torque,
but a caller asking whether the arm can drive something is owed the
other answer too: a trajectory can sit well inside every torque limit
and still ask an axis to turn faster than it can.

**A refusal says where.** `first_violations` holds the first moment the
trajectory is over each kind of limit -- `torque`, `speed`, or
`velocity_step` for a jump in velocity -- with the time, the joint's name,
the value, the limit and the excess, earliest first. It covers the points
and the controller's motion between them, so a time is within 0.1 ms of
the crossing, and it is empty exactly when the trajectory as given was
judged and passed. `message` says the same in words, and so does the
plugin's error in the log, MoveIt having no field for it.

**How much could it carry?** With `payload_range` true, the answer also
says which payloads the trajectory would pass with on its own timing,
`payload_min_kg` to `payload_max_kg`, for the load described by
`payload_offset_m` and `payload_inertia_per_kg_m2`. Look at
`payload_range_status` first: only `range` comes with numbers.
`no_payload` means a torque is over its limit whatever is carried, and
`over_speed` and `velocity_step` that the motion fails for a reason no
payload has to do with. The lower end is above zero when the load is what
balances the arm. It is about the trajectory that was sent, not the
retiming; send that back to ask about it.

## The adapter

MoveIt's planners return a path with no timing; an adapter decides how
fast to traverse it. The stock ones work from velocity and acceleration
limits, which are properties of the joints rather than of the arm --
they do not know the configuration, gravity, or the payload. An arm
holding 7 kg at full extension can be inside every velocity and
acceleration limit and still be asking its elbow for more than it has.

Put this adapter in the pipeline in place of the stock parameterization:

```yaml
ompl:
  planning_plugins:
    - ompl_interface/OMPLPlanner
  response_adapters:
    - default_planning_response_adapters/ValidateSolution
    - torque_aware_trajectory_ros/TorqueAwareTimeParameterization
    - default_planning_response_adapters/DisplayMotionPath
```

The planner stays MoveIt's own OMPL RRTConnect. Only the timing changes.

It reads its parameters from the namespace MoveIt gives it, so they go
under the adapter's own name:

```yaml
torque_aware_time_parameterization:
  payload_kg: 7.0
  limits_yaml: /path/to/config/kuka_iiwa_limits.yaml
  inertia_yaml: /path/to/config/kuka_iiwa_pybullet_inertia.yaml  # or: urdf
  end_effector_link: lbr_iiwa_link_7
  payload_offset_m: [0.0, 0.0, 0.05]
  acceleration_limit_rad_s2: 60.0
  sample_period_s: 0.02
```

`config/torque_certification.yaml` is the full list with comments. The
limits can also be stated as parameters, `limits_joint_names`,
`limits_source`, `torque_limits_nm` and `velocity_limits_rad_s`, in
place of `limits_yaml`. The plugin has the service's rules: without
limits, an inertia source, a `payload_kg`, or the link and centre of mass
of a payload that is not zero, it marks every plan failed.

**The payload can be changed while the node runs.** It is the one thing
about a cell that changes between one motion and the next, so it is
settable on a running node rather than only at launch:

```bash
ros2 param set /move_group <namespace>.payload_kg 7.0
ros2 param set /torque_certifier payload_kg 7.0
```

The next trajectory is timed for the new load. Every other parameter,
`controller_recheck` included, is read when the node starts:
`ros2 param set` on one of them changes nothing until the node is
restarted, for instance with `controller_recheck:=false` on the launch
command. A negative or
non-finite value is refused and the old payload stays in force: a
rejected change must never leave the arm certified against a load
nobody asked for. Models are cached per payload, keyed to the gram, so
alternating between two loads costs a model build only the first
time.

**A misconfigured adapter fails the response; it does not wave it
through.** No limits, a 300 Nm placeholder where a published limit
should be, no robot description, a path that gravity alone puts over a
limit: each of those marks the planning response failed. An adapter
that cannot tell whether a trajectory is within the limits must not
hand it to a controller as if it had checked. A plan that failed before
the adapter ran is left exactly as it was -- someone else's failure is
not ours to relabel.

## What is tested, and what that leaves

`colcon test` runs 38 cases over two suites.

`test_certification` covers what the wrapper does on its own: reading
parameters, refusing the URDF's 300 Nm placeholder, refusing to start
with no limits or no robot, reordering joints by name, refusing a joint
the arm does not have or a configuration missing one, the sampling
convention, the derivative fallbacks, and that 7 kg costs torque at a
standstill and time over a path. Also the two things added after the
demo first ran: the request's scaling factors (half the velocity limit
takes longer and never exceeds half of any axis's limit; half the
acceleration likewise; neither ever relaxes a torque limit; a factor
outside (0, 1] is taken as 1.0 with a warning), and the torque recheck
(on by default here, off-switchable, never shortening anything). And the
controller recheck: on by default here, it certifies the swinging path
at 7 kg between its waypoints; judged as executed, the waypoint-only
timing of that path is over the limit and the checked one is inside;
and the interpolation follows the fields the points carry.

`test_adapter` loads the plugin through pluginlib under the name and
base class MoveIt looks it up by, then puts an untimed three-waypoint
path through it: the result comes back sampled, monotone in time,
carrying velocities, marked succeeded -- and slower with 7 kg on the
flange than without, which is the entire point of the adapter. Two
more cases send it a request at half speed and one with nonsense
factors, and check what comes back.

What that does not cover: a full `move_group` run with a planner, a
planning scene and RViz. That is `torque_aware_demo`, beside this
package.

What the adapter does not check at all: collision. That is MoveIt's
`ValidateSolution`, which should come after this adapter in the
pipeline and checks every waypoint of the timed trajectory against the
live planning scene.
