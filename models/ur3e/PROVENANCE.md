# Where this model came from

`ur3e.urdf` is the Universal Robots UR3e, from
**ur_description** 3.6.1, Universal Robots' own description package
(https://github.com/UniversalRobots/Universal_Robots_ROS2_Description,
tag 3.6.1, commit 3852128295499b52f38f82171f5ff3f21ecdfa22),
`urdf/ur.urdf.xacro` with `ur_type:=ur3e name:=ur3e`.

Expanded with xacro where it was one, then stripped of `visual`, `collision`
and comments. Joints, masses and inertias are as they were, except as said
below. There are no meshes, and nothing to check collisions with.

ur_description calls its inertia tensors cylinder approximations.

**One change to a joint.** `wrist_3_joint` is continuous in the source: the
real joint turns without end. This library refuses a continuous joint, so it
is written here as revolute with a range of +/- 360 degrees. Torque does not
depend on that. On a real UR3e the range is not a limit of the arm.

The limits the certifier uses are not in this file but in
`config/ur3e_limits.yaml`, with their sources.

## Licence

BSD 3-Clause, stated in the package's `package.xml`; `LICENSE` is its licence
file. No meshes are included, so the package's separate terms for some
meshes do not apply.

Product names belong to their makers. This project is not affiliated with or
endorsed by any of them.
