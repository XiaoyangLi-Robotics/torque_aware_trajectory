# Reproducing it

[Back to the README](../README.md)

## Every test, in Docker

```bash
docker build -t torque-aware-trajectory .
docker run --rm torque-aware-trajectory
```

The image starts from `ros:jazzy`, pinned by digest. It installs the four
libraries the alignment depends on at their pinned versions, and builds
the core library and both ROS packages. Running it runs `ci/test.sh`:

* the core library's `ctest`, with every golden alignment test;
* then `colcon test` for the two ROS packages.

It exits non-zero if anything fails.

**The image does not support the GUI demo.** It carries what building
and testing need, and nothing else: no RViz, no `move_group`
executable, no `ros2_control`, and no display. To run the demo or the
measurement, build natively, as described next.

GitHub Actions (`.github/workflows/ci.yml`) runs the same three scripts
in a container from the same image digest, so a green CI run and a
green `docker run` make the same claim.

## Natively, with the demo

On Ubuntu 24.04 with ROS 2 Jazzy from packages.ros.org:

```bash
sudo bash ci/install_deps.sh       # the pinned libraries, as the image does
sudo apt install ros-jazzy-desktop ros-jazzy-moveit \
                 ros-jazzy-ros2-control ros-jazzy-ros2-controllers
bash ci/build.sh                   # core library into ./install, then the ROS packages
bash ci/test.sh                    # every test

source ros/install/setup.bash
# the demonstration: move_group, RViz, mock hardware, the three scenes
ros2 launch torque_aware_demo demo.launch.py run:=true
# the measurement: times all sixty queries both ways, no GUI
ros2 launch torque_aware_demo compare.launch.py output_dir:=/tmp/out
python3 ros/torque_aware_demo/scripts/plot_torque_utilization.py /tmp/out
```

The second `apt install` line is what the demo needs on top of the
pinned libraries. It is how the machine these results came from was set
up, with MoveIt at 2.12.4, `ros2_control` at 4.50.0 and
`ros2_controllers` at 4.43.1. `ros/torque_aware_demo/README.md` says
what each launch file does and what to expect from it.

## When packages.ros.org has moved on

packages.ros.org serves only the newest build of each package. The day a
newer pinocchio, coal, toppra or MoveIt is released there, apt can no
longer install the pinned one.

`ci/install_deps.sh` does not let that pass silently. An apt pin that
matches nothing is ignored without a warning, which was checked: apt
installed 0.6.11 when asked for a toppra 0.6.10 it did not have. So
after installing, the script compares every pinned package with
`ci/versions.env`, and fails, naming the package, if any of them is
something else.

The fix is the ROS snapshot repository, which keeps dated copies of
packages.ros.org. Its 2026-11-16 snapshot,
`http://snapshots.ros.org/jazzy/2026-11-16/ubuntu`, lists exactly the
pinned build of all four. Its package index was read to check that.
`joint_trajectory_controller`, pinned since, has not been checked
against that snapshot.
Building the image against it has not been tried. Point apt at that
snapshot instead of packages.ros.org, following ROS's instructions for
the snapshot repository, which is signed with its own key, and the pins
will resolve again.

Do not fix it by bumping `ci/versions.env`. The golden alignment was
measured against these versions, and a new version needs the alignment
tests rerun and their output read, not just passed.
