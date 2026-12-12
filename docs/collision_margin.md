# Obstacle distance: PyBullet's millimetre

[Back to the README](../README.md)

The prototype's distances come from PyBullet, and PyBullet does two
things to them that have to be accounted for before the two sides can be
compared at all.

**It collides the convex hull of each link's mesh**, not the mesh: it
has no concave collision for a moving body. coal uses whatever mesh it
is handed, so the hulls are computed offline by
tools/make_collision_hulls.py with scipy's ConvexHull (qhull) and
committed under models/kuka_iiwa/meshes/convex/, with
model_convex_collision.urdf pointing at them. Those hulls match the ones
PyBullet simulates to **34 um**, measured as the largest difference of
the two support functions over 4000 directions.

**It inflates every convex-mesh shape by a millimetre** and reports the
distance to the inflated shape. Measured rather than inferred: on a cube
at four separations, through both createCollisionShape and loadURDF,
PyBullet's reported distance was short by 1.000e-3 m every time, while
box against box was exact to the last bit. coal's own mesh-to-box
distance is exact to 1e-11 on the same cube.

So in free space our distances are larger than PyBullet's by more than
nothing and no more than a millimetre -- over the 4510 recorded rows
where both sides see clearance, by 0.26 to 1.00 mm, median 0.74 mm. That
is asserted as a bound rather than smoothed over with a tolerance. Two
of the 4800 rows disagree about whether a link is touching at all, and
both have less than half a millimetre of real clearance, so the
millimetre decides them.

**What this means for the safety distance.** coal computes the exact
distance between the geometry it is given; PyBullet reports the distance
to a shape it has inflated by a millimetre. So the prototype, asked for
a 30 mm safety distance, was in effect enforcing about 31 mm -- and
about 32 mm between two links, since a self-collision pair is inflated
on both sides. **This library does not imitate that margin.** Asked for
30 mm it enforces 30 mm, which is what the number is supposed to mean.
If you want the extra millimetre, or ten, ask for it: raise the safety
distance. A margin buried in the geometry engine is not a safety
property you can reason about, and one that only appears for meshes is
worse -- it would silently vanish the day a link is modelled as a box.

**Between two links there is no depth at all.** coal returns exactly
zero for two intersecting meshes, whether they overlap by a micron or by
a centimetre: three of the recorded self-collision cases, at true depths
of 12.9 and 13.1 mm, all come back as zero. Self-collision is therefore
a yes or no here and not a measurement, which is all the rule asks of
it. Mesh against box does give a depth, which is why the obstacle
numbers below exist at all.

**Penetration depth is not compared.** On the 288 rows where both sides
agree a link is inside an obstacle, the depths differ by a median of
29 mm and up to 199 mm. Each engine recovers a depth with its own
search rather than reading it off the geometry, and nothing in a
certification depends on the number: what matters is the sign, which is
asserted.
