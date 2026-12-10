"""Portable tests for the synthetic integration input; no DDS or Gazebo is started."""

import hashlib
import importlib.util
import math
import struct
import subprocess
import sys
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[2]
GENERATOR = ROOT / "tools/validation/generate_r42_smoke_fixture.py"
LAUNCH = ROOT / "robot/software/ros2_ws/src/duk_gazebo/launch/r42.launch.py"
VERIFIER = ROOT / "tools/environment-check/verify-r42-gazebo.py"


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def generate(target, *, check=True):
    return subprocess.run(
        [sys.executable, str(GENERATOR), str(target)],
        capture_output=True,
        text=True,
        check=check,
    )


def test_generated_package_exercises_real_static_preparation(tmp_path):
    source = tmp_path / "synthetic"
    generate(source)
    assert (source / "SYNTHETIC_FIXTURE").is_file()
    urdf_path = source / "fixture-tree.urdf"
    assert ET.parse(urdf_path).getroot().get("name") == "synthetic_r42_pipeline_fixture"
    launcher = load_module("synthetic_smoke_launch", LAUNCH)
    verifier = load_module("synthetic_smoke_verifier", VERIFIER)
    world_file, ref_description = launcher.prepare(source, tmp_path / "world", "static")
    world = ET.parse(world_file).find("world")
    assert world.get("name") == verifier.WORLD
    model = world.find("model")
    assert model.get("name") == verifier.MODEL and model.findtext("static") == "true"
    assert len(model.findall("link/visual/geometry/mesh")) == 9
    assert len(model.findall("link/collision/geometry/box")) == 9
    assert len(model.findall("frame")) == 4
    digest, meshes, parents, xyz = verifier.source_reference(source)
    assert digest == hashlib.sha256(urdf_path.read_bytes()).hexdigest()
    assert set(meshes.values()) == set((source / "meshes").glob("synthetic_*.stl"))
    assert len(meshes) == len(parents) == 9
    assert xyz["right_wheel"] == (0.30, -0.20, -0.20)
    assert xyz["left_wheel"] == (0.30, 0.20, -0.20)
    assert verifier.check_description(ref_description, meshes, parents)


def test_meshes_are_closed_oriented_boxes(tmp_path):
    source = tmp_path / "fixture"
    generate(source)
    links = ET.parse(source / "fixture-tree.urdf").findall("link")
    assert len(links) == 9
    mesh_digests = set()
    for link in links:
        mesh = source / link.find("visual/geometry/mesh").get("filename")
        raw = mesh.read_bytes()
        mesh_digests.add(hashlib.sha256(raw).hexdigest())
        assert struct.unpack_from("<I", raw, 80) == (12,)
        edges, vertices = Counter(), set()
        for *values, attr in struct.iter_unpack("<12fH", raw[84:]):
            assert attr == 0
            normal, a, b, c = (tuple(values[i : i + 3]) for i in (0, 3, 6, 9))
            ab = tuple(y - x for x, y in zip(a, b, strict=True))
            ac = tuple(y - x for x, y in zip(a, c, strict=True))
            cross = tuple(
                ab[(i + 1) % 3] * ac[(i + 2) % 3] - ab[(i + 2) % 3] * ac[(i + 1) % 3]
                for i in range(3)
            )
            assert normal == pytest.approx([v / math.hypot(*cross) for v in cross])
            assert sum(x * y for x, y in zip(normal, a, strict=True)) > 0
            edges.update([(a, b), (b, c), (c, a)])
            vertices.update([a, b, c])
        assert len(vertices) == 8 and len(edges) == 36
        assert all(n == edges[(b, a)] == 1 for (a, b), n in edges.items())
        extent = [
            max(v[i] for v in vertices) - min(v[i] for v in vertices) for i in range(3)
        ]
        dims = map(float, link.find("collision/geometry/box").get("size").split())
        assert extent == pytest.approx(list(dims))
    assert len(mesh_digests) == 9


def test_generation_is_portable_deterministic_and_never_overwrites(tmp_path):
    a, b = tmp_path / "one", tmp_path / "two"
    generate(a)
    generate(b)

    def content(root):
        return {
            p.relative_to(root): p.read_bytes() for p in root.rglob("*") if p.is_file()
        }

    state = content(a)
    assert state == content(b) and len(state) == 12
    assert generate(a, check=False).returncode != 0 and content(a) == state
    redirected = tmp_path / "redirected"
    redirected.symlink_to(a, target_is_directory=True)
    assert generate(redirected, check=False).returncode != 0 and content(a) == state
