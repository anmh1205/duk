"""Generate a fixed RViz pose with the four-bar cut at C on each side."""

import math
from collections.abc import Sequence
from pathlib import Path
from xml.etree import ElementTree as ET

from duk_core.robot.fourbar import solve_leg_pose
from duk_core.robot.geometry import load_leg_geometry_json

from .preview import (
    DEFAULT_PREVIEW_ANGLE_DEG,
    DISPLAY_WHEEL_WIDTH_M,
    _build_preview,
    numbers,
)


def build_kinematic_description(
    geometry_path: str | Path,
    q_deg: float = DEFAULT_PREVIEW_ANGLE_DEG,
    *,
    mounts_xyz_m: Sequence[tuple[float, float, float]] | None = None,
) -> str:
    """Place the preview visuals on the cut-loop TF tree at one linkage angle."""
    geometry = load_leg_geometry_json(geometry_path)
    q = math.radians(q_deg)
    pose = solve_leg_pose(geometry, q)
    urdf, _, metadata = _build_preview(
        geometry_path, geometry, pose, q_deg, mounts_xyz_m
    )
    robot = ET.fromstring(urdf)
    robot.set("name", "duk_kinematic_preview")
    ab = geometry.ab_angle_rad(q)
    carrier = math.atan2(pose.c[1] - pose.b[1], pose.c[0] - pose.b[0])
    dc = math.atan2(pose.c[1] - pose.d[1], pose.c[0] - pose.d[0])

    def fixed_joint(name, parent, child, xyz, angle):
        ET.SubElement(robot, "link", name=child)
        joint = ET.SubElement(robot, "joint", name=name, type="fixed")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        # Canonical CCW in (x, z) is rotation about negative ROS y.
        ET.SubElement(joint, "origin", xyz=numbers(xyz), rpy=numbers((0, -angle, 0)))

    for side, (mx, y, mz) in zip(("left", "right"), metadata["leg_mounts_xyz_m"]):
        ab_frame, cd_frame = side + "_ab_frame", side + "_cd_frame"
        carrier_frame, wheel_frame = side + "_carrier_frame", side + "_wheel_frame"
        fixed_joint(side + "_ab_angle", "base_link", ab_frame, (mx, y, mz), ab)
        fixed_joint(
            side + "_carrier_relative",
            ab_frame,
            carrier_frame,
            (geometry.ab_m, 0, 0),
            carrier - ab,
        )
        fixed_joint(
            side + "_cd_angle",
            "base_link",
            cd_frame,
            (mx + pose.d[0], y, mz + pose.d[1]),
            dc,
        )
        sign = 1 if geometry.bco_body.o_side_of_bc == "left" else -1
        fixed_joint(
            side + "_wheel_relative",
            carrier_frame,
            wheel_frame,
            (-geometry.bh_m, 0, sign * geometry.oh_m),
            -carrier,
        )
        for joint in list(robot.findall("joint")):
            name = joint.get("name")
            if not name.startswith(side + "_") or not name.endswith("_weld"):
                continue
            part_name = joint.find("child").get("link")
            if part_name == side + "_AB":
                frame, anchor, angle = ab_frame, pose.a, ab
            elif part_name == side + "_CD":
                frame, anchor, angle = cd_frame, pose.d, dc
            elif "_carrier_" in part_name or part_name.endswith(("_pin_B", "_pin_C")):
                frame, anchor, angle = carrier_frame, pose.b, carrier
            elif part_name.endswith(("_wheel", "_hub")):
                frame, anchor, angle = wheel_frame, pose.o, 0
            else:
                continue
            visual = robot.find(f"link[@name='{part_name}']/visual")
            origin = visual.find("origin")
            x, py, z = map(float, origin.get("xyz").split())
            roll, pitch, yaw = map(float, origin.get("rpy").split())
            dx, dz = x - mx - anchor[0], z - mz - anchor[1]
            origin.set(
                "xyz",
                numbers(
                    (
                        math.cos(angle) * dx + math.sin(angle) * dz,
                        py - y,
                        -math.sin(angle) * dx + math.cos(angle) * dz,
                    )
                ),
            )
            origin.set("rpy", numbers((roll, pitch + angle, yaw)))
            joint.find("parent").set("link", frame)
        marker_name = side + "_wheel_marker"
        marker = ET.SubElement(robot, "link", name=marker_name)
        weld = ET.SubElement(robot, "joint", name=marker_name + "_weld", type="fixed")
        ET.SubElement(weld, "parent", link=wheel_frame)
        ET.SubElement(weld, "child", link=marker_name)
        visual = ET.SubElement(marker, "visual", name=marker_name)
        radius = geometry.wheel_radius_m
        # Place the display marker just outside the illustrative tire.
        marker_y = DISPLAY_WHEEL_WIDTH_M / 2 + 0.003
        ET.SubElement(
            visual,
            "origin",
            xyz=numbers((radius * 0.55, marker_y if side == "left" else -marker_y, 0)),
            rpy="0 0 0",
        )
        ET.SubElement(
            ET.SubElement(visual, "geometry"),
            "box",
            size=numbers((radius * 0.7, 0.002, 0.008)),
        )
        material = ET.SubElement(visual, "material", name=marker_name)
        ET.SubElement(material, "color", rgba="0.95 0.95 0.95 1")
    return ET.tostring(robot, encoding="unicode")
