# Where this model came from

`iiwa14.urdf` is the KUKA LBR iiwa 14 R820, from
**iiwa_description** in https://github.com/RobotLocomotion/models, commit
da07bdf71c42d8b37055de871fe83811c4d9a42d, `urdf/iiwa14_no_collision.urdf`.
That repository took it from iiwa_stack and then changed masses, inertias
and collision models. It is not a KUKA file.

Expanded with xacro where it was one, then stripped of `visual`, `collision`
and comments. Joints, masses and inertias are as they were, except as said
below. There are no meshes, and nothing to check collisions with.

KUKA does not publish the arm's masses link by link, so treat these as
estimates. `transmission`, `gazebo` and Drake's own elements were removed too.

The limits the certifier uses are not in this file but in
`config/iiwa14_limits.yaml`, with their sources.

## Licence

BSD 3-Clause, twice: `LICENSE.iiwa_stack.txt` for the original and
`LICENSE.drake.txt` for the changes.

Product names belong to their makers. This project is not affiliated with or
endorsed by any of them.
