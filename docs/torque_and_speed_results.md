# Results: judged on torque and on speed

[Back to the README](../README.md)

[The derating comparison](derating_controller_results.md) judged every
method on torque alone. The plugin's controller recheck looked at torque
alone too, and could certify a trajectory whose motion between the
waypoints was too fast. It has been fixed (`dbdc631`). This is the same
comparison run again with the plugin as it is now, and with speed judged
as well.

## What is judged, fixed before the runs

This section was committed before any run was made.

* **The same as before:** the queries, the planner, its seed and
  settings, the four methods, the payloads, five test runs and five
  replans of the tuning set, a Release build, and the two checks, (b)
  every 1 ms and (b-fine) every 0.1 ms, both through
  `joint_trajectory_controller`'s compiled interpolation.
* **The derating factors are not tuned again.** They are the ones
  committed in `c57a4e8`: global k = 0.083174, and per axis 1, 0.0937, 1,
  0.1113, 1, 0.1066, 1.
* **New: speed.** A query counts against a method when, on the same
  instants, torque is over its limit or |velocity| is over the published
  velocity limit of its joint. The tolerance is 0 for both, and both hold
  for every method alike. The two are counted apart, and so is either.
* **The rules for H1 to H3 stay as pre-registered**, with "over the
  limit" now meaning either. This rerun is not itself pre-registered.
