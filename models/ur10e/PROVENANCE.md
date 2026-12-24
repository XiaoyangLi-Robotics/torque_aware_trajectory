# Where this model came from

`ur10e.urdf` is the Universal Robots UR10e, from
**ur_description** 3.6.1, Universal Robots' own description package
(https://github.com/UniversalRobots/Universal_Robots_ROS2_Description,
tag 3.6.1, commit 3852128295499b52f38f82171f5ff3f21ecdfa22),
`urdf/ur.urdf.xacro` with `ur_type:=ur10e name:=ur10e`.

Expanded with xacro where it was one, then stripped of `visual`, `collision`
and comments. Joints, masses and inertias are as they were, except as said
below. There are no meshes, and nothing to check collisions with.

ur_description calls its inertia tensors cylinder approximations.

The limits the certifier uses are not in this file but in
`config/ur10e_limits.yaml`, with their sources.

## Licence

BSD 3-Clause, stated in the package's `package.xml`; `LICENSE` is its licence
file. No meshes are included, so the package's separate terms for some
meshes do not apply.

Product names belong to their makers. This project is not affiliated with or
endorsed by any of them.
