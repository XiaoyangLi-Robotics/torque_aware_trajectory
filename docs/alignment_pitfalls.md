# Five things that had to match, and did not at first

[Back to the README](../README.md)

Each of these was found by measuring against the recorded prototype
output, and each one moved the answer far more than its description
suggests. They are the reason the golden data exists.

1. **PyBullet ignores the URDF's inertia tensors.** `p.loadURDF`
   without `URDF_USE_INERTIA_FROM_FILE` keeps each link's mass and
   recomputes its inertia from the collision mesh. Link 1's tensor goes
   from (0.1, 0.09, 0.02) in the file to (0.045, 0.041, 0.025) in the
   simulator. Building the pinocchio model from the URDF's own tensors
   left required torque off by up to 4 Nm; rebuilding it from what
   PyBullet actually used brought the error to 2e-13 Nm.
   `config/kuka_iiwa_pybullet_inertia.yaml` carries those values and
   `tools/write_inertia_config.py` regenerates it from the golden data.
2. **toppra's Python and C++ sides read a solution differently.** The
   solver returns a path velocity per gridpoint; Python's default
   parametrizer fits a cubic spline through the gridpoints in time,
   while toppra's C++ side offers only piecewise-constant path
   acceleration. The two agree on position to 1e-7 rad and on duration
   to 2e-8 s, and differ by up to 4 rad/s^2 in acceleration -- which the
   rescaling downstream turns into several per cent of duration, because
   it keys off the largest acceleration. `tat::SplineTrajectory` is a
   port of the Python one.
3. **Fused multiply-add changes a resampling decision.** GCC contracts
   `sum += d*d` into one instruction by default, which is more accurate
   and therefore different. A path segment whose length divides exactly
   into the resampling spacing came out one ulp long and gained a
   waypoint, moving every spline knot after it. The library is built
   with `-ffp-contract=off`.
4. **Boost.JSON's default number parsing is approximate.** It is
   allowed to land one ulp from the nearest double and does. Two joint
   values read that way were enough to insert that same extra waypoint.
   The golden reader asks for `number_precision::precise`.
5. **Summation order shows through a `ceil`.** Eigen may add the squares
   of a difference vector in a vectorized order; numpy, as the prototype
   calls it, adds them in index order. On this data a segment length
   lands within 1e-9 of a whole multiple of the spacing on 66 of 180
   trials, so the last bit decides whether a waypoint is inserted. The
   length is summed explicitly, in index order.
