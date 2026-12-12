# Alignment with the prototype

[Back to the README](../README.md)

Every module was ported against the prototype's own recorded output, in
`test/golden/` (180 trials over three scenes, recorded by
`tools/export_golden.py`), and `ctest` grades the C++ side against it on
every build. Where the two cannot agree exactly, the test asserts a
tolerance chosen in advance, and prints how far apart they actually
are. The right-hand column is that printout, from a run of the tests at
the pinned versions:

| what is compared | on | asserted | measured, worst case |
| --- | --- | --- | --- |
| spline coefficients | 60 splines, 97 412 coefficients of each power | relative to each power's peak, < 1e-9 | 1.4e-14 |
| inverse dynamics | 1400 states each at 0, 2 and 7 kg | relative to max(\|tau\|, 1 Nm), < 1e-6 | 3.8e-14 (2.3e-13 Nm) |
| TOPP-RA duration, solver alone | 180 trials, on the prototype's own spline and gridpoints | relative, <= 1e-6 | 2.4e-7 |
| torque at each output sample, solver alone | 54 439 samples, empty and at 7 kg | within 0.1 Nm or 1e-3 relative | 0.033 Nm |
| trajectory duration, whole pipeline from waypoints | 180 trials | relative, <= 1e-4 | 1.8e-5 |
| peak torque utilization, whole pipeline | 360 (180 trials, two payloads) | absolute, <= 1e-3 | 4.5e-5 |
| torque certification verdict | 360 | identical, except where the prototype's utilization is within 0.99 to 1.01 | 360 of 360 identical |
| trajectory clearance to obstacles | 180 trials | ours minus theirs within [0, 1.05 mm] | 0.33 to 1.00 mm |
| trajectory-level collision verdict | 180 trials | identical, except within that margin of the 30 mm safety distance | 180 of 180 identical |
| link-to-obstacle distance, free space | 4510 rows | ours minus theirs within [0, 1.05 mm] | 0.26 to 1.00 mm |
| touching or not | 4800 rows | reported, not asserted | 2 differ, both with less than 0.5 mm of real clearance |
| feasibility rules the trials never reached | 15 constructed cases | identical, except within PyBullet's 2.1 mm pair margin | 2 differ, both inside it |

Three things about the table.

* **The two layers are there to tell errors apart.** The "solver alone"
  rows feed the C++ solver the prototype's own spline and gridpoints, so
  they measure TOPP-RA and nothing else. The "whole pipeline" rows start
  from the planner's waypoints, so they include every step before the
  solve. The residual in the solver-alone duration, 2.4e-7, has not
  been traced. The C++ toppra here is 0.6.11, the prototype's Python
  toppra is 0.6.3, and that version gap is the first suspect. It is not
  verified.
* **The millimetre is PyBullet's, not an error.** PyBullet reports the
  distance to each convex mesh inflated by a millimetre, and this
  library does not imitate that. [collision_margin.md](collision_margin.md)
  explains it, measures it, and says what it means for the safety
  distance.
* **The last row exists because the recorded trials were not a complete
  test.** In none of the 180 did the arm leave its joint limits or fold
  onto itself. So those rules were ported from reading the prototype's
  source, and were then checked on configurations searched for until
  they trigger each rule. The cases include a pair touching by 0.7 mm,
  a joint a millirad outside its limit, and one exactly on it, which
  counts as inside. `test/golden/feasibility_cases.json` holds PyBullet's
  verdict on each.

The tests behind each row are listed under "The tests" in
[library.md](library.md#the-tests).
