# Architecture

[Back to the README](../README.md)

The question it answers: **can this arm actually execute this trajectory,
given what its joints can produce and what it is carrying?** A path can be
collision-free and kinematically valid and still demand more torque than
an axis can deliver, and more so under payload. This library times the
trajectory so that it does not.

It began as a PyBullet prototype in a graduate course project. This
repository ports the certification half to C++, so it can run inside a
standard planning pipeline instead of beside one, and holds the port to
the prototype's recorded output number by number.

The library itself does not depend on ROS. It is a plain CMake package,
and the wrapper in `ros/` finds it with `find_package` like any other
dependency. That separation is deliberate.

```mermaid
flowchart TB
    subgraph mg["move_group (MoveIt 2, unchanged)"]
        direction LR
        planner["OMPL RRTConnect"]
        adapter["TorqueAwareTimeParameterization<br/>planning response adapter"]
        validate["ValidateSolution<br/>collision, at every 20 ms waypoint"]
        planner -- "geometric path" --> adapter
        adapter -- "timed trajectory" --> validate
    end
    validate --> mock["ros2_control<br/>mock_components"]

    subgraph wrap["torque_aware_trajectory_ros"]
        direction LR
        service["certify_trajectory node<br/>CertifyTrajectory.srv"]
        cert["Certification<br/>parameters, payload, scaling factors"]
        service --> cert
    end
    adapter --> cert

    subgraph core["libtorque_aware: C++17, no ROS"]
        direction LR
        spline["CubicPath<br/>not-a-knot spline"]
        topp["TimeParameterizer<br/>TOPP-RA, Seidel solver:<br/>velocity, acceleration, torque"]
        rescale["time rescaling<br/>velocity and acceleration"]
        check["TorqueChecker<br/>every output sample"]
        recheck{"over a limit?"}
        coll["CollisionChecker<br/>coal; library pipeline only"]
        model["RobotModel<br/>Pinocchio, payload link"]
        spline --> topp --> rescale --> check --> recheck
        recheck -- "yes: slow down by what<br/>the dynamics say, resample" --> check
        recheck -- "no" --> done(["certified trajectory,<br/>or a refusal saying why"])
        model -.-> topp
        model -.-> check
    end
    cert --> spline

    cfg[("config/<br/>published KUKA limits<br/>PyBullet rigid-body parameters")] -.-> model
    golden[("test/golden<br/>the PyBullet prototype's<br/>recorded output")] -. "graded against" .-> core
```

The plugin does one thing inside an otherwise stock pipeline. It
replaces the step that turns a geometric path into a timed trajectory.
Planning, collision validation and execution are MoveIt's and are left
as they are.

The torque recheck loop at the end is on in the plugin and off by
default in the library. With it off, the library computes exactly what
the prototype computed. The library's own collision check works on a
scene description built from a file. It is used by the library pipeline
and by the alignment tests, and is not offered to MoveIt. See "What the
plugin checks" in [results.md](results.md).
