"""Independent URDF forward transforms check the displayed closed-loop geometry."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

from duk_core.robot.fourbar import solve_leg_pose
from duk_core.robot.geometry import load_leg_geometry_json
from duk_description.kinematic_description import build_kinematic_description
from duk_description.preview import DISPLAY_LEG_PLANE_SPACING_M

ROOT = next(
    p for p in Path(__file__).resolve().parents if (p / "compose.yaml").exists()
)
CONFIG = ROOT / "robot/config/physical/duk_leg_geometry.json"


def multiply(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)
    ]


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    x, y, z = xyz
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = (
        math.cos(roll),
        math.sin(roll),
        math.cos(pitch),
        math.sin(pitch),
        math.cos(yaw),
        math.sin(yaw),
    )
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0, 0, 0, 1],
    ]


def point(matrix, value):
    return tuple(
        sum(matrix[i][j] * value[j] for j in range(3)) + matrix[i][3] for i in range(3)
    )


def urdf_transforms(robot):
    result = {"world": transform()}
    joints = list(robot.findall("joint"))
    while joints:
        count = len(joints)
        for joint in list(joints):
            parent, child = (
                joint.find("parent").get("link"),
                joint.find("child").get("link"),
            )
            if parent not in result:
                continue
            origin = joint.find("origin")
            xyz = (
                tuple(map(float, origin.get("xyz", "0 0 0").split()))
                if origin is not None
                else (0, 0, 0)
            )
            rpy = (
                tuple(map(float, origin.get("rpy", "0 0 0").split()))
                if origin is not None
                else (0, 0, 0)
            )
            matrix = multiply(result[parent], transform(xyz, rpy))
            assert joint.get("type") == "fixed"
            result[child] = matrix
            joints.remove(joint)
        assert len(joints) < count, "URDF must form one connected tree"
    return result


@pytest.mark.parametrize("angle_deg", [75, 90, 105, 120])
def test_displayed_links_wheel_and_cut_joint_close_at_each_pose(angle_deg):
    geometry = load_leg_geometry_json(CONFIG)
    robot = ET.fromstring(build_kinematic_description(CONFIG, angle_deg))
    pose = solve_leg_pose(geometry, math.radians(angle_deg))
    height = geometry.wheel_radius_m - pose.o[1]
    matrices = urdf_transforms(robot)
    assert point(matrices["base_link"], (0, 0, 0)) == pytest.approx((0, 0, height))
    for side, sign in (("left", 1), ("right", -1)):
        y = sign * DISPLAY_LEG_PLANE_SPACING_M / 2
        expected = {}
        for name in ("A", "B", "C", "D", "O"):
            x, z = pose.point(name)
            expected[name] = (x, y, height + z)
        assert point(matrices[side + "_ab_frame"], (0, 0, 0)) == pytest.approx(
            expected["A"], abs=1e-11
        )
        assert point(matrices[side + "_carrier_frame"], (0, 0, 0)) == pytest.approx(
            expected["B"], abs=1e-11
        )
        assert point(
            matrices[side + "_carrier_frame"], (geometry.bc_m, 0, 0)
        ) == pytest.approx(expected["C"], abs=1e-11)
        assert point(
            matrices[side + "_cd_frame"], (geometry.cd_m, 0, 0)
        ) == pytest.approx(expected["C"], abs=1e-11)
        assert point(matrices[side + "_wheel_frame"], (0, 0, 0)) == pytest.approx(
            expected["O"], abs=1e-11
        )
        assert matrices[side + "_wheel_frame"][2][3] == pytest.approx(
            geometry.wheel_radius_m, abs=1e-11
        )
        # Verify the actual visual cylinder endpoints, in the cut-loop tree.
        for part, endpoints in (
            ("AB", ("A", "B")),
            ("CD", ("C", "D")),
            ("carrier_BC", ("B", "C")),
            ("carrier_BO", ("B", "O")),
            ("carrier_CO", ("C", "O")),
        ):
            name = side + "_" + part
            visual = robot.find(f"link[@name='{name}']/visual")
            origin = visual.find("origin")
            matrix = multiply(
                matrices[name],
                transform(
                    tuple(map(float, origin.get("xyz").split())),
                    tuple(map(float, origin.get("rpy").split())),
                ),
            )
            length = float(visual.find("geometry/cylinder").get("length"))
            actual = [point(matrix, (0, 0, sign * length / 2)) for sign in (-1, 1)]
            for endpoint in endpoints:
                assert min(math.dist(p, expected[endpoint]) for p in actual) < 1e-10
