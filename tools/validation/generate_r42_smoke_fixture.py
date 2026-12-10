#!/usr/bin/env python3
"""Generate nine synthetic boxes for the R42 static launch/verification pipeline.

This is a format and transport fixture, not robot geometry or mass properties.
No CAD source, network access, ROS installation or external libraries are used.
"""

import argparse
import json
import struct
from pathlib import Path
from xml.etree import ElementTree as ET

_NOTICE = "Synthetic boxes for integration testing only; not robot CAD or dynamics.\n"


def _box_stl(path, size):
    """Write a watertight, outward-wound binary STL centered at the link origin."""
    extent = [dim / 2 for dim in size]
    with path.open("xb") as stream:
        stream.write(b"SYNTHETIC DUK PIPELINE BOX".ljust(80, b"\0"))
        stream.write(struct.pack("<I", 12))
        for axis in range(3):
            u, v = (axis + 1) % 3, (axis + 2) % 3
            for sign in (-1, 1):
                normal = [0, 0, 0]
                normal[axis] = sign
                corners = []
                for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    vertex = [0.0] * 3
                    vertex[axis] = sign * extent[axis]
                    vertex[u], vertex[v] = a * extent[u], sign * b * extent[v]
                    corners.append(vertex)
                for i, j, k in ((0, 1, 2), (0, 2, 3)):
                    stream.write(
                        struct.pack(
                            "<12fH", *normal, *corners[i], *corners[j], *corners[k], 0
                        )
                    )


def _add_link(robot, mesh_dir, name, index):
    # Different dimensions per link expose accidental visual substitutions.
    width, depth, height = ((base + index) / 1000 for base in (40, 32, 24))
    size = (width, depth, height)
    # Uniform, unit-mass (kg) boxes. These arbitrary numbers are not R42 data.
    link = ET.SubElement(robot, "link", name=name)
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass", value="1")
    ET.SubElement(
        inertial,
        "inertia",
        ixx=str((depth**2 + height**2) / 12),
        iyy=str((width**2 + height**2) / 12),
        izz=str((width**2 + depth**2) / 12),
        ixy="0",
        ixz="0",
        iyz="0",
    )
    asset = mesh_dir / f"synthetic_{name}.stl"
    _box_stl(asset, size)
    visual = ET.SubElement(link, "visual", name=f"box_visual_{name}")
    geometry = ET.SubElement(visual, "geometry")
    ET.SubElement(geometry, "mesh", filename=f"meshes/{asset.name}")
    collision = ET.SubElement(link, "collision", name=f"box_collision_{name}")
    ET.SubElement(
        ET.SubElement(collision, "geometry"), "box", size=" ".join(map(str, size))
    )


def generate(target):
    """Create an entirely new package in target; never update existing assets."""
    target.mkdir()  # Refuse *any* existing output (including empty dirs/symlinks).
    mesh_dir = target / "meshes"
    mesh_dir.mkdir()
    (target / "SYNTHETIC_FIXTURE").write_text(_NOTICE, encoding="utf-8")
    robot = ET.Element("robot", name="synthetic_r42_pipeline_fixture")
    _add_link(robot, mesh_dir, "base_link", 0)
    pins = []
    index = 0
    for side, offset in (("left", 0.20), ("right", -0.20)):
        # A, B, C and D form a 0.30 x 0.10 m rectangle at the reference pose.
        for segment, parent, shift in (
            ("ab", "base_link", (0, offset, 0)),
            ("bc", f"{side}_ab", (0.30, 0, 0)),
            ("cd", "base_link", (0, offset, -0.10)),
            ("wheel", f"{side}_bc", (0, 0, -0.20)),
        ):
            child = f"{side}_{segment}"
            index += 1
            _add_link(robot, mesh_dir, child, index)
            joint = ET.SubElement(robot, "joint", name=f"to_{child}", type="continuous")
            ET.SubElement(joint, "parent", link=parent)
            ET.SubElement(joint, "child", link=child)
            ET.SubElement(joint, "origin", xyz=" ".join(map(str, shift)), rpy="0 0 0")
            ET.SubElement(joint, "axis", xyz="0 1 0")
        pins.append(
            {
                "joint": f"{side}_closure_C",
                "axis": "Y",
                "body0": f"{side}_bc",
                "anchor0_m": [0, 0, -0.10],
                "body1": f"{side}_cd",
                "anchor1_m": [0.30, 0, 0],
            }
        )
    ET.indent(robot)
    ET.ElementTree(robot).write(
        target / "fixture-tree.urdf", encoding="utf-8", xml_declaration=True
    )
    metadata = {"cad_mass_kg": 9, "loop_closure": pins, "notice": _NOTICE.strip()}
    (target / "fixture-closures.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "target", type=Path, help="new directory under an existing parent"
    )
    args = parser.parse_args()
    try:
        generate(args.target)
    except OSError as exc:
        parser.exit(1, f"Cannot generate synthetic fixture: {exc}\n")


if __name__ == "__main__":
    main()
