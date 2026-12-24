# Model provenance and licences

[Back to the README](../README.md)

Two arm models are vendored. The KUKA is under `models/kuka_iiwa/`.
`models/kuka_iiwa/PROVENANCE.md` has the details. In short:

* `model.urdf` and `meshes/` are copied verbatim from **pybullet_data**,
  pybullet 3.2.7, `kuka_iiwa/`. That is the model the prototype loaded,
  so both sides compute on the same geometry and masses.
* The URDF carries its own BSD 3-clause header, kept intact: Copyright
  (c) 2015, Robert Krug and Todor Stoyanov, AASS Research Center, Örebro
  University. The header records that it was generated from the
  `lbr_iiwa` xacro and edited for Bullet.
* Bullet's files, pybullet_data included, are under the zlib licence.
  `models/kuka_iiwa/LICENSE.bullet.txt` is that licence as shipped with
  pybullet 3.2.7.
* `meshes/convex/` and `model_convex_collision.urdf` were generated here
  by `tools/make_collision_hulls.py`, as the convex hulls of those
  meshes. Being derived from them, they carry the same two licences.
* The URDF's actuator limits are placeholders: 300 Nm and 10 rad/s on
  every axis. They are not used. The limits in `config/` are KUKA's
  published figures, with their sources cited in the file.

The UR5 is under `models/ur5/`, and is what the tests use as a second
arm. `models/ur5/PROVENANCE.md` has the details. In short:

* `ur5.urdf` was made from Universal Robots' own **ur_description** 3.6.1
  with xacro, and then had its geometry taken out. There are no meshes.
* It is under that package's BSD 3-Clause licence, `models/ur5/LICENSE`.
* Its limits in `config/ur5_limits.yaml` are Universal Robots' published
  figures, with their sources cited in the file.

KUKA and LBR iiwa are KUKA's names for its robot, and UR5 is Universal
Robots'. This project is not affiliated with or endorsed by either.
