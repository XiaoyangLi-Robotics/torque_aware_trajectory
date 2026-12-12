# Where this model came from

`model.urdf` and `meshes/` are copied verbatim out of **pybullet_data**
(pybullet 3.2.7, `pybullet_data/kuka_iiwa/`), which is the model the
PyBullet prototype this library is ported from loaded at run time. They
are vendored here so the C++ results are compared against the prototype's
numbers on exactly the same geometry and inertias, rather than on whatever
a future pip release happens to ship.

Two licences apply, and both travel with the files:

* The URDF carries its own BSD 3-clause header, kept intact at the top of
  `model.urdf`: Copyright (c) 2015, Robert Krug & Todor Stoyanov, AASS
  Research Center, Örebro University, Sweden. It was generated from the
  `lbr_iiwa` xacro (https://github.com/rtkg/lbr_iiwa) and edited by
  kohlhoff for Bullet, as that header records.
* Bullet's own files, pybullet_data included, are zlib-licensed;
  `LICENSE.bullet.txt` is Bullet's licence text as shipped in the
  pybullet 3.2.7 distribution.

## What in it is not trustworthy

The URDF's actuator limits are placeholders, not KUKA's figures: every
axis is given `effort="300"` Nm and `velocity="10"` rad/s. The real
published per-axis limits are in `config/kuka_iiwa_limits.yaml` with their
sources, and the code refuses to run on the 300 Nm placeholder. Nothing
here should read limits out of the URDF.

## What was generated here, and from what

`meshes/convex/link_*.stl` and `model_convex_collision.urdf` are not from
pybullet_data. They are generated, and they can be regenerated:

```
python tools/make_collision_hulls.py
```

The script reads each mesh named inside a `<collision>` block of
`model.urdf` -- `meshes/link_0.stl` through `meshes/link_7.stl`, the
files described above -- takes the convex hull of its vertices with
`scipy.spatial.ConvexHull` (qhull), and writes that hull as a binary STL
with every facet turned outwards. `model_convex_collision.urdf` is
`model.urdf` with only the collision mesh filenames swapped for those
hulls; visuals, inertias, joints and limits are untouched.

They exist because PyBullet collides a moving body using the convex hull
of its collision mesh rather than the mesh, so comparing against the
prototype's distances means computing against the same shape. The hulls
here match the ones PyBullet simulates to 34 um, measured by support
function over 4000 directions; `docs/collision_margin.md` has the rest of that
measurement. Being derived files they carry the licences of their
sources, which are the two above.
