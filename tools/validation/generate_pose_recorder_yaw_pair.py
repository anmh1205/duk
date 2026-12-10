"""Generate matched public Gazebo transport controls. Does not run a simulator."""

import argparse
import hashlib
import json
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

SOURCE_REL = "robot/simulation/worlds/pose-recorder-fixture.sdf"
SOURCE = Path(__file__).resolve().parents[2] / SOURCE_REL
# A changed controller, plugin or world-frame force is not automatically yaw-equivariant.
# Only update this public input pin after reviewing the full scene and its frame semantics.
SOURCE_LF_SHA256 = "84f15029e7f51ead33b6933408507fb3b09e59aae8e454cbfe5f1443b80c82ff"
WORLD = "duk_pose_fixture_world"
MODEL = "duk_pose_fixture"


def vector(element, size):
    if element is None or not element.text or element.attrib:
        raise ValueError("expected a plain world-frame vector or radian Euler pose")
    values = tuple(map(float, element.text.split()))
    if len(values) != size or not all(map(math.isfinite, values)):
        raise ValueError(f"expected {size} finite numbers")
    return values


def write_new(path, data):
    with path.open("xb") as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())


def generate(output: Path):
    if SOURCE.resolve(strict=True) != SOURCE:
        raise ValueError("the reviewed public fixture must not be a symlink")
    source = SOURCE.read_bytes()
    if hashlib.sha256(source.replace(b"\r\n", b"\n")).hexdigest() != SOURCE_LF_SHA256:
        raise ValueError(
            "public fixture changed; review its yaw-equivariance before use"
        )
    xml = ET.fromstring(
        source, ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    )
    worlds = xml.findall("world")
    if len(worlds) != 1 or worlds[0].get("name") != WORLD:
        raise ValueError("expected the single public fixture world")
    world = worlds[0]
    models = world.findall("model")
    if len(models) != 1 or models[0].get("name") != MODEL:
        raise ValueError("expected the single public fixture model")
    if any(
        xml.find(f".//{tag}") is not None for tag in ("include", "mesh", "collision")
    ):
        raise ValueError("this control is for the public contact-free fixture only")
    gravity = vector(world.find("gravity"), 3)
    if gravity[:2] != (0, 0) or gravity[2] >= 0:
        raise ValueError("expected downward vertical gravity")
    pose = models[0].find("pose")
    x, y, z, roll, pitch, yaw = vector(pose, 6)

    files = {}
    scenes = []
    for degrees in (0, 30):
        # SDFormat fixed-axis XYZ: R = Rz(yaw) Ry(pitch) Rx(roll).
        # Left multiply the complete transform: both position and orientation rotate.
        t = math.radians(degrees)
        c, s = math.cos(t), math.sin(t)
        result = (c * x - s * y, s * x + c * y, z, roll, pitch, yaw + t)
        stem = f"yaw-{degrees:03}"
        name = stem + ".sdf"
        if degrees == 0:
            data = source  # byte-identical baseline, including comments
        else:
            pose.text = " ".join(format(v, ".17g") for v in result)
            data = ET.tostring(xml, encoding="utf-8", xml_declaration=True)
        files[name] = data
        scenes.append(
            {
                "world_yaw_offset_deg": degrees,
                "initial_model_pose_xyz_rpy_rad": result,
                "sdf": name,
                "sha256": hashlib.sha256(data).hexdigest(),
                "suggested_capture_file": stem + ".capture.json",
            }
        )
    manifest = {
        "schema": "duk.pose-recorder-yaw-pair.v1",
        "scope": "Generated inputs only: open-tree pose transport / frame-invariance control; no closed-chain, contact or robot validation.",
        "transform": "T_world_model(theta) = Rz_world(theta) @ T_world_model(source)",
        "source": SOURCE_REL,
        "source_sha256": hashlib.sha256(source).hexdigest(),
        "world": WORLD,
        "model": MODEL,
        "gravity_world_m_s2": gravity,
        "scenes": scenes,
    }
    # A failed run may leave a directory: its mere existence is NOT completion.
    output.mkdir(mode=0o700)  # Refuse even an empty existing directory.
    for name, data in files.items():
        write_new(output / name, data)
    marker = output / "manifest.json"
    pending = output / ".manifest.json.partial"
    write_new(pending, (json.dumps(manifest, indent=2) + "\n").encode("utf-8"))
    # Link a closed, complete file as an atomic, no-overwrite completion marker.
    os.link(pending, marker)
    pending.unlink()
    return marker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "output", type=Path, help="new output directory under an existing parent"
    )
    args = parser.parse_args()
    try:
        print(generate(args.output))
    except (ValueError, OSError, ET.ParseError) as exc:
        parser.exit(1, f"{parser.prog}: {exc}\n")


if __name__ == "__main__":
    main()
