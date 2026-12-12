"""Write the convex hull of every collision mesh, as its own mesh file.

Why this exists: PyBullet collides a dynamic body using the convex hull
of each link's collision mesh -- it has no concave collision for moving
bodies -- while coal uses whatever mesh it is handed. Handing it the
hulls makes the two agree about what shape the arm is. The hulls are
computed here, once, and committed, so the comparison does not depend
on whether the installed coal was built with qhull (the one in ROS 2
Jazzy was not: ConvexBase::convexHull is declared in its headers and
absent from the library).

The hull comes from scipy.spatial.ConvexHull, which is qhull -- the same
library Bullet's own hull utilities are usually checked against, though
not the same code. Bullet computes its hulls with btConvexHullComputer,
so a facet here and there may be merged differently; the numbers in
test/golden/README.md say how closely the result matches in practice.

Writes, under models/kuka_iiwa/:
  meshes/convex/link_N.stl        the hull of each collision mesh
  model_convex_collision.urdf     the URDF with collision meshes swapped
                                  for those hulls, visuals untouched

Run from the repository root:
  python tools/make_collision_hulls.py
"""

import argparse
import os
import re
import struct
import sys

import numpy as np
from scipy.spatial import ConvexHull


def read_stl(path):
    """Vertices and triangles of an STL file, binary or ASCII."""
    with open(path, "rb") as handle:
        data = handle.read()
    # A binary STL is 84 bytes of preamble plus 50 per triangle. The
    # word "solid" at the start is not proof of ASCII: Blender writes it
    # into the binary header too, which is why the length decides.
    if len(data) >= 84:
        count = struct.unpack("<I", data[80:84])[0]
        if len(data) == 84 + 50 * count:
            triangles = np.frombuffer(
                data, dtype=np.dtype([
                    ("normal", "<3f4"), ("vertices", "<3,3f4"),
                    ("attribute", "<u2"),
                ]), count=count, offset=84,
            )
            return triangles["vertices"].astype(float).reshape(-1, 3), count
    text = data.decode("utf-8", errors="replace")
    points = np.array(
        [[float(x) for x in match.groups()] for match in re.finditer(
            r"vertex\s+(-?[\d.eE+-]+)\s+(-?[\d.eE+-]+)\s+(-?[\d.eE+-]+)", text
        )], dtype=float,
    )
    if points.size == 0:
        raise ValueError(f"{path}: not a mesh this understands")
    return points, points.shape[0] // 3


def write_stl(path, points, triangles, header):
    """Write a binary STL, every facet turned to face outwards."""
    centroid = points.mean(axis=0)
    records = bytearray()
    records += header.encode("utf-8")[:80].ljust(80, b"\0")
    records += struct.pack("<I", len(triangles))
    for triangle in triangles:
        corners = points[triangle]
        normal = np.cross(corners[1] - corners[0], corners[2] - corners[0])
        length = np.linalg.norm(normal)
        normal = normal / length if length > 0 else normal
        # A convex body's outward direction is away from its centroid.
        if np.dot(normal, corners.mean(axis=0) - centroid) < 0:
            corners = corners[[0, 2, 1]]
            normal = -normal
        records += struct.pack("<3f", *normal)
        for corner in corners:
            records += struct.pack("<3f", *corner)
        records += struct.pack("<H", 0)
    with open(path, "wb") as handle:
        handle.write(bytes(records))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default="models/kuka_iiwa",
                        help="directory holding model.urdf and meshes/")
    arguments = parser.parse_args()

    model_directory = os.path.abspath(arguments.model)
    urdf_path = os.path.join(model_directory, "model.urdf")
    with open(urdf_path, encoding="utf-8") as handle:
        urdf = handle.read()

    # Only the collision blocks. The visual meshes stay as they are:
    # nothing computes against them.
    collision_blocks = re.findall(r"<collision>.*?</collision>", urdf,
                                  flags=re.S)
    referenced = []
    for block in collision_blocks:
        for name in re.findall(r'<mesh\s+filename="([^"]+)"', block):
            if name not in referenced:
                referenced.append(name)
    if not referenced:
        print("no collision meshes in the URDF", file=sys.stderr)
        return 1

    output_directory = os.path.join(model_directory, "meshes", "convex")
    os.makedirs(output_directory, exist_ok=True)

    print(f"{len(referenced)} collision meshes")
    rows = []
    for name in referenced:
        source = os.path.join(model_directory, name)
        points, triangle_count = read_stl(source)
        hull = ConvexHull(points)
        hull_points = hull.points[hull.vertices]
        # Reindex the simplices onto the kept points.
        lookup = {original: index
                  for index, original in enumerate(hull.vertices)}
        simplices = np.array([[lookup[index] for index in simplex]
                              for simplex in hull.simplices])
        target_name = os.path.join("meshes", "convex",
                                   os.path.basename(name))
        write_stl(os.path.join(model_directory, target_name), hull_points,
                  simplices, f"convex hull of {name} (scipy ConvexHull)")
        rows.append((name, triangle_count, simplices.shape[0], hull.volume))
        print(f"  {name}: {triangle_count} triangles, "
              f"{points.shape[0]} vertices -> hull {simplices.shape[0]} "
              f"triangles, {hull_points.shape[0]} vertices, "
              f"volume {hull.volume * 1e6:.1f} cm^3")
        urdf = urdf.replace(f'<mesh filename="{name}"/>',
                            f'<mesh filename="{target_name}"/>')

    # Put the swap back only inside collision blocks: the replace above
    # hit visuals too if they shared a filename, so rebuild from the
    # original text to be sure.
    with open(urdf_path, encoding="utf-8") as handle:
        original = handle.read()

    def swap(match):
        block = match.group(0)
        for name in referenced:
            block = block.replace(
                f'<mesh filename="{name}"/>',
                f'<mesh filename="meshes/convex/{os.path.basename(name)}"/>')
        return block

    converted = re.sub(r"<collision>.*?</collision>", swap, original,
                       flags=re.S)
    note = ("<!-- Generated by tools/make_collision_hulls.py. Identical to\n"
            "     model.urdf except that every collision mesh is replaced by\n"
            "     its convex hull, which is the shape PyBullet actually\n"
            "     collides a dynamic body with. Do not edit by hand. -->\n")
    destination = os.path.join(model_directory, "model_convex_collision.urdf")
    # The note goes after the XML declaration, which has to be the very
    # first thing in the file.
    declaration = re.match(r"\s*<\?xml[^>]*\?>\s*", converted)
    if declaration:
        converted = (converted[: declaration.end()] + note +
                     converted[declaration.end():])
    else:
        converted = note + converted
    with open(destination, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(converted)
    print(f"wrote {destination}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
