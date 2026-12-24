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

## Results

Run on 24 December 2026: nine arms, two loads, two acceleration limits, 60
paths, so 2160 paths each timed both ways.

* **Torque-aware: none over a torque or speed limit,** and none refused. That
  is what the library promises, since it slows a path down until its own check
  passes. What this adds is that the promise holds on eight more arms, under a
  check five times finer. It is not a failure rate for real robots.
* **At 60 rad/s^2 with the rated payload, 51 to 60 of 60 plain timings are
  over a torque limit** on every arm, at up to 9.25 times it. Being
  torque-aware costs a median 8 % to 32 % more time.
* **At 10 rad/s^2 it still matters, for fewer paths:** 3 to 40 of 60 are over.
  The median path takes no longer on eight of the nine arms, and 4 % longer on
  the UR10e.
* **Empty at 10 rad/s^2 it hardly matters:** one path of 540 is over in
  torque, by 2 %.
* **The UR10e is the one closest to its limits.** Its elbow is over on all 60
  paths at 60 rad/s^2 with 12.5 kg, and only holding still at the hardest of
  its configurations already takes 91 % of a joint's limit.

"Worst" is the highest torque, or for the torque-aware timing the highest of
torque and speed, as a multiple of the limit. Duration is the median over the
paths.

**Rated payload, 60 rad/s^2**

| arm | load | plain: over torque | worst | plain: over speed | aware: over torque or speed | worst | aware: refused | duration, aware / plain |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| UR3e | 3 kg | 53 of 60 | 3.06x | 2 | 0 of 60 | 0.9993x | 0 | 1.080 |
| UR5 (CB3) | 5 kg | 51 of 60 | 4.92x | 6 | 0 of 60 | 0.9993x | 0 | 1.114 |
| UR5e | 5 kg | 54 of 60 | 5.42x | 6 | 0 of 60 | 0.9994x | 0 | 1.125 |
| UR10e | 12.5 kg | 60 of 60 | 9.25x | 7 | 0 of 60 | 0.9998x | 0 | 1.318 |
| UR16e | 16 kg | 59 of 60 | 5.55x | 7 | 0 of 60 | 0.9995x | 0 | 1.152 |
| Franka FER (Panda) | 3 kg | 57 of 60 | 4.22x | 9 | 0 of 60 | 0.9996x | 0 | 1.123 |
| Franka FR3 | 3 kg | 60 of 60 | 4.65x | 9 | 0 of 60 | 0.9996x | 0 | 1.194 |
| KUKA iiwa 7 R800 | 7 kg | 60 of 60 | 4.91x | 14 | 0 of 60 | 0.9993x | 0 | 1.111 |
| KUKA iiwa 14 R820 | 14 kg | 60 of 60 | 4.87x | 24 | 0 of 60 | 0.9992x | 0 | 1.087 |

**Rated payload, 10 rad/s^2**

| arm | load | plain: over torque | worst | plain: over speed | aware: over torque or speed | worst | aware: refused | duration, aware / plain |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| UR3e | 3 kg | 3 of 60 | 1.16x | 0 | 0 of 60 | 0.9993x | 0 | 1.000 |
| UR5 (CB3) | 5 kg | 7 of 60 | 1.23x | 0 | 0 of 60 | 0.9992x | 0 | 1.000 |
| UR5e | 5 kg | 12 of 60 | 1.34x | 0 | 0 of 60 | 0.9993x | 0 | 1.000 |
| UR10e | 12.5 kg | 40 of 60 | 2.40x | 0 | 0 of 60 | 0.9998x | 0 | 1.038 |
| UR16e | 16 kg | 20 of 60 | 1.68x | 0 | 0 of 60 | 0.9995x | 0 | 1.000 |
| Franka FER (Panda) | 3 kg | 9 of 60 | 1.35x | 1 | 0 of 60 | 0.9995x | 0 | 1.000 |
| Franka FR3 | 3 kg | 21 of 60 | 1.56x | 0 | 0 of 60 | 0.9998x | 0 | 1.000 |
| KUKA iiwa 7 R800 | 7 kg | 15 of 60 | 1.30x | 0 | 0 of 60 | 0.9993x | 0 | 1.000 |
| KUKA iiwa 14 R820 | 14 kg | 10 of 60 | 1.42x | 0 | 0 of 60 | 0.9992x | 0 | 1.000 |

**Empty, 60 rad/s^2**

| arm | load | plain: over torque | worst | plain: over speed | aware: over torque or speed | worst | aware: refused | duration, aware / plain |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| UR3e | 0 kg | 14 of 60 | 1.73x | 2 | 0 of 60 | 0.9990x | 0 | 1.000 |
| UR5 (CB3) | 0 kg | 30 of 60 | 2.51x | 6 | 0 of 60 | 0.9990x | 0 | 1.002 |
| UR5e | 0 kg | 39 of 60 | 3.02x | 6 | 0 of 60 | 0.9998x | 0 | 1.020 |
| UR10e | 0 kg | 49 of 60 | 3.16x | 7 | 0 of 60 | 0.9990x | 0 | 1.053 |
| UR16e | 0 kg | 25 of 60 | 1.74x | 7 | 0 of 60 | 0.9990x | 0 | 1.000 |
| Franka FER (Panda) | 0 kg | 46 of 60 | 2.44x | 9 | 0 of 60 | 0.9998x | 0 | 1.025 |
| Franka FR3 | 0 kg | 49 of 60 | 3.07x | 9 | 0 of 60 | 0.9996x | 0 | 1.064 |
| KUKA iiwa 7 R800 | 0 kg | 30 of 60 | 1.64x | 14 | 0 of 60 | 0.9990x | 0 | 1.003 |
| KUKA iiwa 14 R820 | 0 kg | 12 of 60 | 1.36x | 24 | 0 of 60 | 0.9990x | 0 | 1.001 |

**Empty, 10 rad/s^2**

| arm | load | plain: over torque | worst | plain: over speed | aware: over torque or speed | worst | aware: refused | duration, aware / plain |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| UR3e | 0 kg | 0 of 60 | 0.56x | 0 | 0 of 60 | 0.9939x | 0 | 1.000 |
| UR5 (CB3) | 0 kg | 0 of 60 | 0.65x | 0 | 0 of 60 | 0.9962x | 0 | 1.000 |
| UR5e | 0 kg | 0 of 60 | 0.75x | 0 | 0 of 60 | 0.9962x | 0 | 1.000 |
| UR10e | 0 kg | 0 of 60 | 0.83x | 0 | 0 of 60 | 0.9970x | 0 | 1.000 |
| UR16e | 0 kg | 0 of 60 | 0.51x | 0 | 0 of 60 | 0.9970x | 0 | 1.000 |
| Franka FER (Panda) | 0 kg | 0 of 60 | 0.79x | 1 | 0 of 60 | 0.9990x | 0 | 1.000 |
| Franka FR3 | 0 kg | 1 of 60 | 1.02x | 0 | 0 of 60 | 0.9989x | 0 | 1.000 |
| KUKA iiwa 7 R800 | 0 kg | 0 of 60 | 0.49x | 0 | 0 of 60 | 0.9977x | 0 | 1.000 |
| KUKA iiwa 14 R820 | 0 kg | 0 of 60 | 0.44x | 0 | 0 of 60 | 0.9954x | 0 | 1.000 |

## The dynamics, against MuJoCo

500 random states per arm and load, up to 180 deg/s and 60 rad/s^2. The
largest difference on any joint is 2.7e-12 Nm. Both sides read the same URDF,
so this checks the calculation and not the file. Every row is in
[`mujoco.csv`](../results/arm_survey/mujoco.csv).

## What to know before using these numbers

* **Not a comparison of arms.** The paths differ, because the joint ranges do,
  and so do the loads. A higher count does not make an arm worse.
* **Plain is not MoveIt's TOTG.** It is this library's own solver without
  torque. The comparison with TOTG is [inside MoveIt](torque_and_speed_results.md),
  on the iiwa 7 only.
* **The acceleration limits are not the makers'.** Universal Robots does not
  publish any. Franka does: 10 rad/s^2 on every joint of the FR3, which is the
  setting here, and 7.5 to 20 on the FER.
* **The masses and inertias are those of the description files.** Universal
  Robots' inertias are cylinder approximations, the iiwa 14's are not KUKA's,
  and the FER's `fer_link4` has principal moments that no solid body can have,
  short by 0.0011 kg m^2. The library does not check for that in a link of the
  URDF; MuJoCo does. It was left as published.
* **UR3e:** its last joint turns without end and the library refuses such a
  joint, so the model has it at +/- 360 degrees.
* **FR3:** its speed limit falls near the ends of a joint's range. That is not
  modelled.
* **No friction, a point mass for a load, and published maximum torques:**
  [limits.md](limits.md) applies to every arm here. Universal Robots says its
  figures are the joint's own and not fully usable by an application.

**Left out:** arms for which no torque limits were found in a source that
could be cited. Universal Robots' table has none for the UR20 and UR30. The
Kinova Gen3 was not tried: its joints turn without end.

## Running it again

With the library built and installed (`ci/build.sh`), from the repository's
root. The survey takes about six minutes, on one core, and gives the same file
byte for byte on the same machine:

```bash
source /opt/ros/jazzy/setup.bash
cmake -S tools/arm_survey -B build/arm_survey -DCMAKE_PREFIX_PATH=$PWD/install
cmake --build build/arm_survey
build/arm_survey/survey . > results/arm_survey/trials.csv
python3 tools/arm_survey/summarize.py < results/arm_survey/trials.csv
python3 tools/arm_survey/compare_mujoco.py build/arm_survey \
  > results/arm_survey/mujoco.csv    # needs mujoco, numpy and pyyaml
```

The recorded run used pinocchio 4.1.0, coal 3.0.3 and toppra 0.6.11, the
versions in `ci/versions.env`, but built outside ROS.
