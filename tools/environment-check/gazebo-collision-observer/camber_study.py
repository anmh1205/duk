"""Signed-camber public geometry control. Inputs are static Gazebo ECM observations."""

import math
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

CASES = (("camber_minus10", -10), ("camber_zero", 0), ("camber_plus10", 10))
SCOPE = (
    "Static synthetic Gazebo ECM geometry. Disk/cylinder gaps and support sets "
    "are analytic inferences; not engine distance, contact, force or robot data."
)
# Frozen for these fixtures only. Do not use this roundoff tolerance to label
# an arbitrary real wheel's axial support as nonunique.
ATOL = 1e-8
MIN_WIDTH_CONTRAST_M = 0.005


def write_world(base, target, angle):
    """Three isolated worlds reuse the observer and exact scopes of the baseline."""
    xml = ET.parse(base)
    rig = xml.find("./world/model[@name='test_rig']")
    rig.find("pose").text = "0.2 -0.3 0.4 30 0 0"  # inherited degrees=true
    for side, x, width in (("left", -0.25, 0.02), ("right", 0.25, 0.08)):
        link = rig.find(f"link[@name='{side}_link']")
        link.find("pose").text = f"{x} 0 0.17 0 0 0"
        collision = link.find(f"collision[@name='{side}_cylinder']")
        collision.find("pose").text = f"0 0 0 {angle - 90} 0 0"  # degrees=true
        collision.find("geometry/cylinder/radius").text = "0.12"
        collision.find("geometry/cylinder/length").text = str(width)
    ground = xml.find("./world/model[@name='test_ground']")
    ground.find("pose").text = "0.2 -0.3 0.4 0 0 0"
    ground.find("link/pose").text = "0 0 0 0 0 0"
    ground.find("link/collision/pose").text = "0 0 0 30 0 0"  # degrees=true
    ground.find("link/collision/geometry/plane/normal").text = "0 0 1"
    xml.write(target, encoding="utf-8", xml_declaration=True)


def dot(a, b):
    return math.fsum(x * y for x, y in zip(a, b, strict=True))


def cross_norm(a, b):
    return math.hypot(
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def check(observed, expected, name):
    if not math.isfinite(observed) or abs(observed - expected) > ATOL:
        raise ValueError(f"{name}: expected {expected!r}; got {observed!r}")


def score(obs, angle, native):
    """Project measured geometry; test against fixture-frame endpoint arithmetic."""
    native.validate_header(obs)
    if not re.fullmatch(r"8\.15\.0(?:[-+][\w.-]+)?", obs["gz_sim_build_version"]):
        raise ValueError("expected the registered Gazebo Sim 8.15.0 build")
    ground = obs["ground"]
    if (ground["scope"], ground["kind"]) != (
        "test_ground::plane_link::support_plane",
        "plane",
    ):
        raise ValueError("incorrect plane scope or geometry")
    # World checks are independent of the SDF parser. Plane-local basis is
    # tilted 30 degrees around world X. C lies 0.17m above its plane.
    n = ground["normal_world"]
    p = ground["position_world_m"]
    native.check_vec(n, [0, -0.5, math.sqrt(3) / 2])
    native.check_vec(p, [0.2, -0.3, 0.4])
    native.check_q(
        ground["quaternion_world_wxyz"],
        [math.cos(math.pi / 12), math.sin(math.pi / 12), 0, 0],
    )
    rad = math.radians(angle)
    rotation = math.radians(angle - 60)
    rows = {}
    for side, offset, width in (("left", -0.25, 0.02), ("right", 0.25, 0.08)):
        row = obs[side]
        if (row["scope"], row["kind"]) != (
            f"test_rig::{side}_link::{side}_cylinder",
            "cylinder",
        ):
            raise ValueError("incorrect cylinder scope or geometry")
        axis = row["axis_world"]
        center = row["position_world_m"]
        native.check_q(
            row["quaternion_world_wxyz"],
            [math.cos(rotation / 2), math.sin(rotation / 2), 0, 0],
        )
        native.check_vec(axis, [0, -math.sin(rotation), math.cos(rotation)])
        native.check_vec(
            center, [0.2 + offset, -0.3 - 0.085, 0.4 + 0.17 * math.sqrt(3) / 2]
        )
        radius, length = row["radius_m"], row["length_m"]
        native.check_vec([radius, length], [0.12, width])

        u = dot(axis, n)
        height = dot([x - y for x, y in zip(center, p, strict=True)], n)
        disk = height - radius * cross_norm(axis, n)
        reduction = length / 2 * abs(u)
        gap = disk - reduction
        check(u, math.sin(rad), "signed camber projection")
        check(height, 0.17, "normal height")
        # Oracle in plane coordinates: rotate about X then choose the lower
        # of the two end-ring lowest points, independently of ECM axes/poses.
        end_heights = [
            0.17 - 0.12 * math.cos(rad) + end * math.sin(rad)
            for end in (-width / 2, width / 2)
        ]
        check(gap, min(end_heights), "finite cylinder gap")
        check(disk, 0.17 - 0.12 * math.cos(rad), "disk gap")
        # At nominal zero both rim labels are valid; the whole axial interval
        # is a minimum in the ideal fixture. Do not infer a measured contact.
        if angle == 0:
            support = [-length / 2, length / 2]
        else:
            s = -math.copysign(length / 2, u)
            check(s, -width / 2 if angle > 0 else width / 2, "lower end")
            support = [s, s]
        rows[side] = {
            "full_width_m": length,
            "axis_dot_normal": u,
            "normal_height_m": height,
            "inferred_disk_gap_m": disk,
            "inferred_cylinder_gap_m": gap,
            "inferred_width_reduction_m": reduction,
            "nominal_axial_support_interval_m": support,
        }
    contrast = (
        rows["left"]["inferred_cylinder_gap_m"]
        - rows["right"]["inferred_cylinder_gap_m"]
    )
    check(contrast, 0.03 * abs(math.sin(rad)), "narrow minus wide gap")
    if angle != 0 and contrast < MIN_WIDTH_CONTRAST_M:
        raise ValueError("tilted wide/narrow control has insufficient contrast")
    return {"wheels": rows, "narrow_minus_wide_gap_m": contrast}


def study(tmp, build, base, sources, native):
    """Keep separate valid component observations even on a numeric rejection."""
    cases = {}
    for name, degrees in CASES:
        world = tmp / f"{name}.sdf"
        write_world(base, world, degrees)
        entry = {"camber_deg": degrees, "world_sha256": native.sha256(world)}
        cases[name] = entry
        try:
            obs = native.read_observation(native.observe(world, build))
            # Reject nonfinite or nonstandard JSON before retaining raw data.
            entry["observation"] = obs
            entry["inference"] = score(obs, degrees, native)
            entry["accepted"] = True
        except (KeyError, TypeError, ValueError) as exc:
            entry.update(accepted=False, rejection=str(exc)[:1500])
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            # Preserve previous valid observations; a failed process never
            # becomes a substitute numeric sample. Do not archive process logs.
            entry.update(
                accepted=False, rejection=f"native run failed: {type(exc).__name__}"
            )
    return {
        "schema": "duk.public.static-wheel-camber.v1",
        "scope": SCOPE,
        "accepted": all(c["accepted"] for c in cases.values()),
        "absolute_tolerance": ATOL,
        "minimum_nonzero_width_contrast_m": MIN_WIDTH_CONTRAST_M,
        "source_sha256": sources | {"camber_study.py": native.sha256(Path(__file__))},
        "plugin_sha256": native.sha256(build / "libduk_collision_observer.so"),
        "cases": cases,
    }
