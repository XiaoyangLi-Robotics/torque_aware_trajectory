# Use it with your robot

[Back to the README](../README.md)

The defaults are the KUKA's, and only for the KUKA. Another arm has to be
described, and anything left out is refused, not filled in. It needs four
things:

1. **A URDF** whose links have real masses and inertias, and whose moving
   joints are all revolute with a range. A gripper's moving joints are not
   the arm's: fix them. What is fixed to the arm counts as part of it.
2. **A limits file**, with the published torque and velocity limit of
   every joint under that joint's name, and where the numbers come from.
   [`config/ur5_limits.yaml`](../config/ur5_limits.yaml) is an example to
   copy. Limits are never read from the URDF, where they are often
   placeholders. If your arm's torque limits are not published, there is
   nothing to certify against: do not guess them.
3. **Where the inertias come from:** `inertia_yaml:=urdf` for the ones in
   the URDF, or a file of your own.
4. **The payload:** its mass, the link it is fixed to, and its centre of
   mass in that link's frame, in metres. `payload_kg:=0` if there is none.
   Without `payload_inertia_per_kg_m2` it is a point mass, which asks less
   torque than a real load.

The tests do this with a second arm, a Universal Robots UR5 with 3 kg, and
CI runs them. From the root of this repository, once built:

```bash
source ros/install/setup.bash
ros2 launch torque_aware_trajectory_ros certify_trajectory.launch.py \
  urdf:=$PWD/models/ur5/ur5.urdf limits_yaml:=$PWD/config/ur5_limits.yaml \
  inertia_yaml:=urdf end_effector_link:=tool0 \
  payload_kg:=3.0 payload_offset_m:="[0.0, 0.0, 0.05]"
```

Then, in another terminal, ask it to time a path. Joints are matched by
name, so their order in the message does not matter:

```bash
source ros/install/setup.bash
ros2 service call /certify_trajectory \
  torque_aware_trajectory_ros/srv/CertifyTrajectory "{trajectory: {
  joint_names: [elbow_joint, shoulder_lift_joint, shoulder_pan_joint,
                wrist_1_joint, wrist_2_joint, wrist_3_joint],
  points: [{positions: [1.8, -1.6, 0.0, -1.8, -1.57, 0.0]},
           {positions: [1.1, -1.0, 0.7, -1.5, -1.2, 0.5]},
           {positions: [0.4, -0.4, 1.4, -1.2, -0.8, 1.0]}]}}"
```

Before relying on the answer, check the limits it says it used:
`torque_limit_nm` in the response is one per name in `joint_names`, and
the node logs their source when it starts.

**In MoveIt,** the plugin takes the same settings as parameters, and the
URDF from `move_group`: see
[the wrapper's README](../ros/torque_aware_trajectory_ros/README.md#the-adapter).
The planning group has to be the whole arm.

**From C++ directly,** the library refuses less, because it cannot know
what you left out:

```cpp
const auto limits = tat::Limits::fromYaml("my_arm_limits.yaml");
const tat::RobotModel arm("my_arm.urdf", limits,
                          {3.0, "tool0", {0.0, 0.0, 0.08}});
```

> **Set the payload's centre of mass yourself.** In `tat::Payload` it
> defaults to the origin of the link the payload is fixed to. The service
> and the plugin refuse a payload without one; the library does not, and
> certifies as if the load sat right at that origin. A load that is really
> further out usually needs more torque than that, so the answer can be a
> wrong pass.

**What was checked, and what was not.** The KUKA's dynamics were compared
with the PyBullet prototype's. The UR5's were compared with MuJoCo's
`mj_inverse`, in 500 random states empty and 500 with 3 kg: no joint's
torque differed by more than 4.0e-13 Nm.
[`tools/ur5_mujoco/compare.py`](../tools/ur5_mujoco/compare.py) does that; it
is run by hand, not in CI. Both sides read the same URDF, so it checks the
calculation, not the masses and lengths in the file. The tests check the
UR5's torque by hand calculation in one pose, and its timings against its
limits. The acceleration limit of 60 rad/s^2 is the
prototype's setting, not a figure for your arm: set
`acceleration_limit_rad_s2` to what your controller accepts, among the
plugin's parameters or, for the service, in
[`config/torque_certification.yaml`](../ros/torque_aware_trajectory_ros/config/torque_certification.yaml).
[docs/limits.md](limits.md) applies to any arm.

## Sending your own trajectory to the service

The `certify_trajectory`
service judges a trajectory on the motion the controller would execute
from it, and the controller picks its interpolation from what the
points carry:

* **Positions only: refused.** The controller moves in a straight line
  from point to point, so wherever the path bends, the velocity jumps
  in zero time. No arm can follow that, and no torque limit holds
  through it, so such a trajectory is never certified.
* **What to send instead:** velocities and accelerations with every
  point. The controller then fits a quintic between the points, and
  that quintic is what gets judged.

`controller_recheck` is read when the node starts. Changing it with
`ros2 param set` has no effect until the node is restarted; only
`payload_kg` can be changed on a running node.
