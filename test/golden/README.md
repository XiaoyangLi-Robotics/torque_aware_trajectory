# Golden data

What the PyBullet prototype computes, recorded run by run. The C++ side
is graded against these files; nothing here is a target someone chose,
it is all output from the prototype at commit `90affea` (its v1.0 tag).

Produced by `tools/export_golden.py`, which imports the prototype's own
modules and calls them. It never reimplements any of them, and it writes
nothing inside the prototype's checkout. To regenerate:

```
<prototype>/.venv/Scripts/python.exe tools/export_golden.py \
    --v1 <path to a v1.0 checkout> --out test/golden --part all
python tools/split_splines.py --golden test/golden
python tools/check_rerun.py  --v1 <path to a v1.0 checkout> --golden test/golden
```

Every floating-point number is written by Python's `repr`: the shortest
text that reads back as the identical double. In the JSON files they are
plain JSON numbers, in the CSVs plain fields. A correctly-rounded reader
(Boost.JSON, `std::strtod`) gives back bit-identical values, so a
comparison can be as tight as the computation deserves rather than as
tight as the file format allows. Verified from C++: reading
`trajectories/single_box/baseline/trial_0000.json` with Boost.JSON
returns 0.70931053927868859 s for the duration the prototype recorded as
0.7093105392786886 -- the same double, printed to a different number of
digits.

## Files

| file | what is in it |
|---|---|
| `manifest.json` | versions, seeds, limits, and a summary of each part |
| `scene.json` | the world: base pose, gravity, joint limits, link names and masses, the three obstacle scenarios, how the payload is attached |
| `inverse_dynamics.csv` | 200 random (q, q̇, q̈) through PyBullet inverse dynamics at 0, 2 and 7 kg -- the same 200 triples at each payload |
| `collision_configurations.csv` | the 200 configurations used below |
| `feasibility_cases.json` | fifteen configurations that trigger the feasibility rules the trials never reached, with PyBullet's verdict on each |
| `collision_distances.csv` | for each of them, each link's distance to the nearest obstacle, in each scenario |
| `benchmark/<scenario>__<condition>.csv` | the re-run's own benchmark CSV, in the prototype's format |
| `trajectories/<scenario>/<condition>/trial_NNNN.json` | per trial: the geometric path, how it was parameterized, the timed trajectory, the certification verdicts, and the required torque at every sample |
| `splines/<scenario>/trial_NNNN.json` | the fitted spline for that trial's path: breakpoints and cubic coefficients |

## The three conditions

Identical seeds, identical planning, one variable changed -- how the
path is timed:

| condition | second-order constraint |
|---|---|
| `baseline` | flat 60 rad/s² acceleration limit only |
| `constrained_empty` | the same, plus a torque constraint built on the empty arm |
| `constrained_payload` | the same, plus a torque constraint built on the arm carrying 7 kg |

The path is the same in all three -- `tools/split_splines.py` checks
that, by requiring the fitted spline to be byte-identical across them
before it stores one copy.

## Things the C++ side has to match that are not in the prototype's API

These are the reason the exporter captures more than the prototype
returns. Each one is a default that differs between the two toppra
builds, or a step that happens outside the solver:

1. **Discretization, per constraint.** Recorded in every trial file
   under `parameterization.constraints`, read off the constraint object
   at run time rather than inferred from the source. The Python run uses
   Collocation for velocity (toppra's Python base-class default, which
   `JointVelocityConstraint` has no parameter to change), and
   Interpolation for acceleration and for torque. C++ toppra defaults
   every constraint to Interpolation, so the velocity constraint has to
   be set back to Collocation explicitly.
2. **The solver.** Python asks for `seidel`. C++ toppra defaults to
   qpOASES and has to be given `toppra::solver::Seidel` explicitly.
3. **The gridpoints.** Python passes an explicit
   `linspace(0, 1, min(max(101, 10 × waypoints), 3000))`; the count is
   in `parameterization.gridpoints`. C++ needs `setGridpoints` with the
   same vector, not `setN`.
4. **The spline's boundary condition.** Python fits a not-a-knot cubic
   spline (scipy's default); C++ toppra's own `CubicSpline` is
   fixed-boundary only. The coefficients are exported so the identical
   curve can be rebuilt, and the C++ side fits its own not-a-knot spline
   and is tested against these coefficients.
5. **The time rescaling after TOPP-RA.** What the prototype returns is
   not TOPP-RA's trajectory: it resamples on a 2001-point grid, divides
   by the worst velocity/acceleration overshoot, adds a 0.1 % margin,
   and repeats up to twice on the returned sample grid. Both durations
   are recorded (`toppra_duration_sec` and `duration_sec`, with their
   ratio as `time_scale`), so the solver and the rescaling can be
   compared separately.

## Reproduction

`tools/check_rerun.py` compares the re-run against the CSVs committed in
the prototype's own `results/raw/torque_rate/`, trial by trial and column
by column. Wall-clock columns are excluded -- they measure the machine,
not the computation. Everything else has to be identical, and is.

## The scene file carries the rules, not just the geometry

`scene.json` records three things the C++ side would otherwise have to
repeat as constants, and would then be free to get wrong:

* `pybullet_link_dynamics` -- the mass and inertia PyBullet actually
  used for every link, at each payload. It is not what the URDF says;
  see the repository README.
* `ground_plane` -- pybullet_data's `plane.urdf` is a 200 x 200 x 10 m
  box whose top face is z = 0, not a half space. It is an obstacle in
  every trial, and it is the nearest one for most configurations, so a
  clearance number computed without it is not comparable.
* `feasibility` -- the arguments the experiment gave its feasibility
  checker: a 30 mm safety distance, a 0.5 m query distance beyond which
  a pair is not considered at all, self-collision on, the 21
  non-adjacent link pairs it checks, and the base link being exempt
  from the ground it stands on. A sample is infeasible if a joint is
  outside its limits, if any obstacle distance is at or below zero, if
  the smallest one is below the safety distance, or if any of those
  link pairs touch.

Distances in these files are PyBullet's, which means they are short by
up to the millimetre it adds to every convex mesh. The repository README
measures that; the tests assert it as a bound rather than absorbing it
into a tolerance.
