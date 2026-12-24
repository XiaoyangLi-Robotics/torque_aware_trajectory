# Where this model came from

`ur5.urdf` is the UR5 from **ur_description** 3.6.1, Universal Robots'
own description package
(https://github.com/UniversalRobots/Universal_Robots_ROS2_Description),
as the Debian package `ros-jazzy-ur-description`
3.6.1-1noble.20261212.233719, SHA-256
`98389e17e02ddfaa8850a351e35d0f006a1696c7a9c06b3941f133b1ae337f4b`.

It is the second arm the tests certify. It is here without its geometry,
because inverse dynamics reads none: there are no meshes, and nothing to
check collisions with. It was made with:

```
xacro /opt/ros/jazzy/share/ur_description/urdf/ur.urdf.xacro \
  ur_type:=ur5 name:=ur5 > full.urdf
python3 tools/strip_urdf_geometry.py full.urdf models/ur5/ur5.urdf
```

Links, joints, masses and inertias are as xacro wrote them.

## Licence

BSD 3-Clause, stated in the package's `package.xml`. `LICENSE` is the
licence file of the 3.6.1 source, which names no copyright holder; the
authors are listed in the comment at the top of the URDF. The package's
meshes for some other arms are under separate terms. None are used here.

## What to know about its numbers

* **Limits:** the certifier does not read them from the URDF. They are in
  `config/ur5_limits.yaml`, with their sources.
* **Inertias:** ur_description says its inertia tensors are cylinder
  approximations, and refers to Universal Robots' published DH and
  dynamics parameters for the centres of mass.
* **Kinematics:** nominal. A real UR arm has its own calibration.

UR5 and Universal Robots are that company's names. This project is not
affiliated with or endorsed by Universal Robots.
