#!/usr/bin/env python3
"""Drop every <visual> and <collision> from a URDF, and materials with them.

What is left is all that inverse dynamics reads: links, joints, masses and
inertias, as they were. Comments are kept, apart from the banner xacro
writes, which names a path on the machine that ran it.

    python3 tools/strip_urdf_geometry.py full.urdf out.urdf
"""
import sys
import xml.etree.ElementTree as ElementTree


def main(source, target):
    parser = ElementTree.XMLParser(
        target=ElementTree.TreeBuilder(insert_comments=True))
    robot = ElementTree.parse(source, parser).getroot()
    for parent in list(robot.iter()):
        for child in list(parent):
            if child.tag in ("visual", "collision", "material"):
                parent.remove(child)
    ElementTree.indent(robot)
    with open(target, "w", encoding="utf-8", newline="\n") as handle:
        handle.write('<?xml version="1.0"?>\n')
        handle.write(ElementTree.tostring(robot, encoding="unicode") + "\n")


if __name__ == "__main__":
    main(*sys.argv[1:])
