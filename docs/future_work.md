# Future work

[Back to the README](../README.md)

* **Check collision between the output samples, against MoveIt's own
  scene.** MoveIt's `ValidateSolution` checks the timed trajectory at
  its waypoints, 20 ms apart, and not the motion between them. OMPL
  checked the path more finely before timing. But the timed trajectory
  follows a spline through that path, not the straight segments OMPL
  checked. The next step is a denser check between samples, done in the
  plugin or right after it, against the `move_group`'s live planning
  scene.

  It should not be done with the library's own collision checker. That
  checker works on a scene description built from a file. Running it
  inside MoveIt would put two descriptions of the same cell in one
  pipeline, able to disagree, with no way to say which is right.
* **Narrow the limits listed in [limits.md](limits.md).** In order of how much each would
  change the answer:
  * identified dynamic parameters for a real arm, in place of
    PyBullet's;
  * a friction model;
  * the rating behind each torque limit, peak or continuous, with a
    thermal budget if it is a peak.
