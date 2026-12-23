# Where the numbers hold, and where they do not

[Back to the README](../README.md)

"Certified" here means certified against a model. These are the places
that model is known to differ from a real iiwa. None of them is hidden
in the code, and each is a reason not to read a utilization of 99.9% as
"safe on the robot".

* **The inertia parameters are PyBullet's, computed from the collision
  meshes.** The link masses come from the URDF. The inertia tensors do
  not come from KUKA or from any identification of a real arm. PyBullet
  recomputed them from the collision meshes as if each link were a
  solid of uniform density, and the prototype's numbers were produced
  with them. They are used here because the goal was to compute what
  the prototype computed (see [alignment_pitfalls.md](alignment_pitfalls.md)).
  Against the URDF's own tensors the required torque differs by up to
  4 Nm, and a real arm will differ from both. The payload is a
  rigid body of any mass, and a point mass unless it is given an inertia
  of its own. A real load is not a point: turning it takes more torque
  than the model then says, most of it at the wrist. Only 0, 2 and 7 kg
  were compared with the prototype. Other masses follow from the same
  equations, in which torque is linear in the payload's mass, and are
  checked for that and against the same body written into the URDF.
* **Friction is not modelled.** Viscous and Coulomb friction are both
  zero. Real joints lose torque in the gearbox, so a real axis needs
  more torque than the model says for the same motion. The margin to
  the limit is therefore smaller than the reported utilization
  suggests.
* **It is not known whether the torque limits are peak or continuous
  ratings.** `config/kuka_iiwa_limits.yaml` holds KUKA's published
  "maximum torque" per axis: 176, 176, 110, 110, 110, 40 and 40 Nm. It
  records its sources, and neither source says which kind of rating
  this is.
  * If it is a short-term peak, a trajectory that sits near it for long
    or repeats in a cycle can still overheat a motor.
  * If it is a continuous rating, the certification is conservative.

  There is also no speed-dependent torque curve and no limit on torque
  rate. A test refuses the URDF's placeholder of 300 Nm on every axis.
* **The duration of a single path is sensitive to where its samples
  land.** A trajectory is sampled every 20 ms, and the rescaling and the
  controller recheck stretch it until what those samples describe is
  inside the limits. A slightly different duration moves every sample, so
  a tiny change in an input can change how far one path is stretched.
  Measured on 30 recorded paths at each of 0, 2 and 7 kg, with the
  velocity limits changed by at most 0.3 % (from rounded figures to the
  published ones): the solver's own answer moved by at most 0.22 %, while
  the final duration of single paths moved by up to about 10 % (from
  -11.5 % to +9.6 %, both at 7 kg). The median change was +0.04 % to
  +0.21 %, and no verdict changed. So compare settings by the median over
  many paths, not by one path.
* **Mock controller only. Verified in simulation only.** The MoveIt
  demo executes on `ros2_control`'s `mock_components`, which reports
  back exactly the state it was commanded. So there is no tracking
  error, no controller dynamics, no sensor noise and no real hardware
  anywhere in this repository. Nothing here says how a real iiwa would
  track these trajectories, and nothing here is a safety argument about
  a real cell.
* **The arm is rigid.** The joints are modelled as stiff, and the
  iiwa's joint elasticity is not represented.
* **Collision between output samples is not checked.** MoveIt's
  `ValidateSolution` checks the timed trajectory at its 20 ms waypoints.
  See [future_work.md](future_work.md).
