# Nine arms

[Back to the README](../README.md)

Does the library do on other arms what it does on the KUKA iiwa 7? This is a
survey of the core library on nine arms whose makers publish torque limits.
**It is not a MoveIt run:** no planner, no scene, no TOTG, no robot.

## The rules, written before the first run

* **Arms and loads:** [`tools/arm_survey/arms.yaml`](../tools/arm_survey/arms.yaml).
  Each arm is run empty and with its maker's rated payload, a point mass
  50 mm out from the flange. An arm is in only if a source for its torque
  limits could be cited.
* **Paths:** 60 per arm, from one fixed seed. Three joint configurations each:
  the first anywhere in the middle 80 % of the joints' ranges, the next two
  each within 1.2 rad of the one before on every joint. No collision check of
  any kind, so an arm may pass through itself or the floor. Nothing is
  filtered or redrawn.
* **Two timings of each path,** both by TOPP-RA, with the same velocity limits
  (the maker's) and the same acceleration limit:
  * *plain:* torque left out;
  * *torque-aware:* this library as the MoveIt plugin runs it.
* **Two acceleration limits,** the same for every arm: 60 rad/s^2, this
  repository's setting, and 10 rad/s^2, a moderate one. The first makes torque
  matter; the second shows how much it still does.
* **The check:** the motion `joint_trajectory_controller` would execute, every
  0.02 ms and at every waypoint, five times finer than the library's own
  check. Over means above 100 % of a published limit, with no tolerance.
* **Refusals are counted, not dropped.** A path the arm cannot even hold still
  on under that load is one that slowing down cannot help.
