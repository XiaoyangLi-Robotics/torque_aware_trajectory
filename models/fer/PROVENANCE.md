# Where this model came from

`fer.urdf` is the Franka Emika Robot (FER, Panda), from
**franka_description** 2.9.0, Franka Robotics' own description package
(https://github.com/frankaemika/franka_description, commit
7aeeddc449edf8d62b594f9e36a81da53e7796f9),
`robots/fer/fer.urdf.xacro` with `hand:=false`.

Expanded with xacro where it was one, then stripped of `visual`, `collision`
and comments. Joints, masses and inertias are as they were, except as said
below. There are no meshes, and nothing to check collisions with.

The masses and inertias are the ones in the package's
`inertials.yaml`. The bare arm, without the Franka Hand.

The limits the certifier uses are not in this file but in
`config/fer_limits.yaml`, with their sources.

## Licence

Apache License 2.0: `LICENSE` and `NOTICE` are the package's. The file was
modified as described above.

Product names belong to their makers. This project is not affiliated with or
endorsed by any of them.
