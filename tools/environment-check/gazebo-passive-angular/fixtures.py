#!/usr/bin/env python3
"""Emit public synthetic inputs. A generated SDF is not a measured simulation."""

import argparse
import hashlib
import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from itertools import product
from pathlib import Path

HERE = Path(__file__).resolve().parent
UPSTREAM = HERE.parents[2] / "robot/simulation/worlds/public-loop-upstream"
MODEL_SHA256 = "3f51a031b6837ced716cbbf18c1d92bee6b31e77080921364a51edc604f1fc4e"
LICENSE_SHA256 = "84196621b0f615a83cb6a84af04630f1b44d50aba2edc155dd337ee59d331919"
WORLD = "duk_loop_bench"
MODEL = "closed_loop_demo_model"
HORIZON_NS = 240_000_000
GRAVITY = (0.0, 0.0, -9.81)
WHEEL_MASS = 0.2  # kg, added ideal solid cylinder (not tire material parameters)
RADIUS = 0.12
WIDTH = 0.04
TIRE_OFFSET = (0.4, 0, -0.04)  # tire center in link_4 frame
INERTIA_TAGS = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
COMPONENTS = ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))
POSE_TOPIC = f"/world/{WORLD}/model/{MODEL}/pose"
CONTACT_TOPIC = "/duk_passive/contact"
# SDF requests only; neither backend selection nor fallback use is measured here.
REQUESTED_PRIMARY_SOLVER = "pgs"
REQUESTED_COLLISION_DETECTOR = "ode"


@dataclass(frozen=True)
class Case:
    topology: str
    dt_ns: int
    ground: str
    order: str

    @property
    def name(self):
        dt = {1_000_000: "0.001", 500_000: "0.0005"}[self.dt_ns]
        return f"{self.topology}-{dt}-{self.ground}-{self.order}"


CASES = tuple(
    Case(*values)
    for values in product(
        ("passive", "fixed"),
        (1_000_000, 500_000),
        ("near", "offset"),
        ("ground_first", "robot_first"),
    )
)


def _digest(data):
    return hashlib.sha256(data).hexdigest()


def _pinned_source():
    model = (UPSTREAM / "model.sdf").read_bytes()
    license_text = (UPSTREAM / "LICENSE").read_bytes()
    if (_digest(model), _digest(license_text)) != (MODEL_SHA256, LICENSE_SHA256):
        raise ValueError("upstream model or MIT notice differs from reviewed input")
    return ET.fromstring(model).find("model"), license_text.decode()


def _text(node, tag, value):
    child = ET.SubElement(node, tag)
    child.text = str(value)
    return child


def _numbers(values):
    return " ".join(format(x, ".17g") for x in values)


def _pose(node):
    return [float(x) for x in node.findtext("pose", "0 0 0 0 0 0").split()]


def _central_tensor(inertial):
    return [float(inertial.findtext("inertia/" + tag)) for tag in INERTIA_TAGS]


def _add_wheel(model):
    """Combine the original bar and a +Y-axis wheel about their compound COM."""
    bar = model.find("link[@name='link_4']")
    body = bar.find("inertial")
    if _pose(body) != [0.0] * 6:
        raise ValueError("parallel-axis formula expects original COM at bar origin")
    m = float(body.findtext("mass"))
    total = m + WHEEL_MASS
    c = [WHEEL_MASS * x / total for x in TIRE_OFFSET]
    _text(body, "pose", _numbers([*c, 0, 0, 0]))
    body.find("mass").text = str(total)
    rr = RADIUS * RADIUS
    radial = WHEEL_MASS * (3 * rr + WIDTH * WIDTH) / 12
    diagonal = [radial, WHEEL_MASS * rr / 2, radial]
    # Sum of the parallel-axis shifts to the compound COM reduces to
    # (m * mw)/(m + mw) times (|d|² I - d dᵀ), with d the center separation.
    reduced = WHEEL_MASS * m / total
    d2 = sum(x * x for x in TIRE_OFFSET)
    for tag, (i, j), bare in zip(
        INERTIA_TAGS, COMPONENTS, _central_tensor(body), strict=True
    ):
        moment = bare + (diagonal[i] if i == j else 0.0)
        moment += reduced * ((d2 if i == j else 0.0) - TIRE_OFFSET[i] * TIRE_OFFSET[j])
        body.find("inertia/" + tag).text = format(moment, ".17g")
    for kind, name in (("collision", "tire"), ("visual", "synthetic_wheel")):
        node = ET.SubElement(bar, kind, name=name)
        _text(node, "pose", _numbers([*TIRE_OFFSET, -math.pi / 2, 0, 0]))
        geom = ET.SubElement(ET.SubElement(node, "geometry"), "cylinder")
        _text(geom, "radius", RADIUS)
        _text(geom, "length", WIDTH)
    # Keep the reviewed default contact surface. Do not claim zero friction.
    sensor = ET.SubElement(bar, "sensor", name="tire_contacts", type="contact")
    _text(sensor, "always_on", "true")
    contact = ET.SubElement(sensor, "contact")
    _text(contact, "collision", "tire")
    _text(contact, "topic", CONTACT_TOPIC)


def _inertials(model):
    return {
        link.get("name"): {
            "mass": float(link.findtext("inertial/mass")),
            "inertia": _central_tensor(link.find("inertial")),
            "inertial_pose": _pose(link.find("inertial")),
            "link_pose": _pose(link),
        }
        for link in model.findall("link")
    }


def _anchors(model, links):
    # The pinned rest LINK frames in this model are parallel, even though one
    # *inertial* frame is rotated. SDF joint pose defaults relative to child.
    if any(any(body["link_pose"][3:]) for body in links.values()):
        raise ValueError("rest link orientation no longer matches anchor convention")
    anchors = {}
    for joint in model.findall("joint"):
        parent = joint.findtext("parent")
        child = joint.findtext("child")
        c = _pose(joint)[:3]
        p = [
            links[child]["link_pose"][i] + c[i] - links[parent]["link_pose"][i]
            for i in range(3)
        ]
        anchors[joint.get("name")] = {
            "parent": parent,
            "child": child,
            "parent_xyz": p,
            "child_xyz": c,
        }
    # The detachable rigid connection is defined by link frames, not an SDF
    # joint node, so specify its independently checked rest landmarks.
    anchors["closure"] = {
        "parent": "link_2",
        "child": "dummy_link",
        "parent_xyz": [0.0, 0.0, -0.25],
        "child_xyz": [0.0, 0.0, 0.0],
    }
    return anchors


def build_fixture(case):
    """Return deterministic (SDF text, declared-input ledger), never native data."""
    if type(case) is not Case or case not in CASES or type(case.dt_ns) is not int:
        raise ValueError("case is not one of the 16 reviewed inputs")
    model, notice = _pinned_source()
    model.set("name", MODEL)
    _text(model, "pose", "0 0 0.72 0 0 0")
    model.remove(model.find("joint[@name='fix_base_to_world']"))
    _add_wheel(model)
    links = _inertials(model)
    anchors = _anchors(model, links)
    if case.topology == "fixed":
        for joint in model.findall("joint"):
            model.remove(joint)
        model.remove(model.find("plugin[@name='gz::sim::systems::DetachableJoint']"))
        for child in links:
            if child != "base_link":
                joint = ET.SubElement(
                    model, "joint", name="reference_weld_" + child, type="fixed"
                )
                _text(joint, "parent", "base_link")
                _text(joint, "child", child)

    pose_publisher = ET.SubElement(
        model,
        "plugin",
        name="gz::sim::systems::PosePublisher",
        filename="gz-sim-pose-publisher-system",
    )
    _text(pose_publisher, "topic", POSE_TOPIC)
    for key in ("publish_model_pose", "publish_link_pose", "use_pose_vector_msg"):
        _text(pose_publisher, key, "true")
    for key in (
        "publish_visual_pose",
        "publish_collision_pose",
        "publish_sensor_pose",
        "publish_nested_model_pose",
        "static_publisher",
    ):
        _text(pose_publisher, key, "false")

    root = ET.Element("sdf", version="1.9")
    root.append(ET.Comment("\nPublic upstream model license:\n" + notice + "\n"))
    world = ET.SubElement(root, "world", name=WORLD)
    _text(world, "gravity", "0 0 -9.81")
    physics = ET.SubElement(world, "physics", name="declared", type="ignored")
    _text(physics, "max_step_size", "0.001" if case.dt_ns == 1_000_000 else "0.0005")
    _text(physics, "real_time_factor", "0.15")
    dart = ET.SubElement(physics, "dart")
    _text(dart, "collision_detector", REQUESTED_COLLISION_DETECTOR)
    _text(ET.SubElement(dart, "solver"), "solver_type", REQUESTED_PRIMARY_SOLVER)
    engine = ET.SubElement(
        world,
        "plugin",
        name="gz::sim::systems::Physics",
        filename="gz-sim-physics-system",
    )
    _text(ET.SubElement(engine, "engine"), "filename", "gz-physics-dartsim-plugin")
    ET.SubElement(
        world,
        "plugin",
        name="gz::sim::systems::Contact",
        filename="gz-sim-contact-system",
    )
    ET.SubElement(
        world,
        "plugin",
        name="duk::PassiveAngularObserver",
        filename="libduk_passive_angular_observer.so",
    )

    ground = ET.Element("model", name="ground")
    _text(ground, "static", "true")
    _text(
        ground,
        "pose",
        _numbers([0.65, 0 if case.ground == "near" else 3, -0.05, 0, 0, 0]),
    )
    contact = ET.SubElement(
        ET.SubElement(ground, "link", name="body"), "collision", name="floor"
    )
    _text(ET.SubElement(ET.SubElement(contact, "geometry"), "box"), "size", "2 2 0.1")
    world.extend((ground, model) if case.order == "ground_first" else (model, ground))
    ET.indent(root)
    sdf = ET.tostring(root, encoding="utf-8", xml_declaration=True).decode() + "\n"
    ledger = {
        "scope": "DECLARED_PUBLIC_INPUT_ONLY",
        "requested_primary_solver": REQUESTED_PRIMARY_SOLVER,
        "requested_collision_detector": REQUESTED_COLLISION_DETECTOR,
        "source_sha256": MODEL_SHA256,
        "license_sha256": LICENSE_SHA256,
        "sdf_sha256": _digest(sdf.encode()),
        "case": case.name,
        "world": WORLD,
        "model_pose": _pose(model),
        "gravity": list(GRAVITY),
        "links": links,
        # Same link landmarks used to compare both topologies. In the
        # fixed control these are not seven additional physical joints.
        "anchors": anchors,
        "anchor_scope": "matched_link_landmarks_not_native_joint_roster",
        "wheel_collision": MODEL + "::link_4::tire",
        "floor_collision": "ground::body::floor",
        "wheel_radius": RADIUS,
        "wheel_width": WIDTH,
        "wheel_center_link4": list(TIRE_OFFSET),
        "floor_pose": _pose(ground),
        "floor_size": [2, 2, 0.1],
        "pose_topic": POSE_TOPIC,
        "contact_topic": CONTACT_TOPIC,
        "dt_ns": case.dt_ns,
        "horizon_ns": HORIZON_NS,
        "topology": case.topology,
        "ground": case.ground,
        "order": case.order,
    }
    return sdf, ledger


def write_fixture(case, path):
    """Write the inspectable world at path; return its exact input ledger."""
    sdf, ledger = build_fixture(case)
    with Path(path).open("xb") as handle:
        handle.write(sdf.encode())
    return ledger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    if args.output_dir.is_symlink() or any(args.output_dir.iterdir()):
        parser.error("choose a fresh empty directory for declared fixture evidence")
    entries = {
        c.name: write_fixture(c, args.output_dir / (c.name + ".sdf")) for c in CASES
    }
    with (args.output_dir / "declared-fixtures.json").open(
        "x", encoding="utf-8"
    ) as handle:
        json.dump(entries, handle, indent=2, sort_keys=True, allow_nan=False)
        handle.write("\n")


if __name__ == "__main__":
    main()
