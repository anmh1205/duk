"""Offline oracle and fail-closed tests; these do not run the Gazebo server."""

import copy
import importlib.util
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

SPEC = importlib.util.spec_from_file_location(
    "duk_collision_runner", Path(__file__).with_name("run_fixture.py")
)
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


def transform(elem):
    pose = elem.find("pose")
    out = np.eye(4)
    if pose is not None:
        values = np.fromstring(pose.text, sep=" ")
        out[:3, :3] = Rotation.from_euler(
            "xyz", values[3:], degrees=pose.get("degrees") == "true"
        ).as_matrix()
        out[:3, 3] = values[:3]
    return out


@pytest.fixture
def computed():
    """Reference from SDF via SciPy homogeneous matrices, NOT runtime evidence."""
    world = ET.parse(runner.WORLD).find("world")
    obs = {
        "schema": "duk.gazebo.ecm-collision.v1",
        "source": "PostUpdate.ECM",
        "world": world.get("name"),
        "gz_sim_build_version": "8.0.0",
        "iteration": 3,
        "sim_time_ns": 3_000_000,
    }
    for model in world.findall("model"):
        for link in model.findall("link"):
            collision_name = {
                "left_link": "left_cylinder",
                "right_link": "right_cylinder",
                "plane_link": "support_plane",
            }[link.get("name")]
            coll = link.find(f"collision[@name='{collision_name}']")
            T = transform(model) @ transform(link) @ transform(coll)
            q = Rotation.from_matrix(T[:3, :3]).as_quat()
            kind = coll.find("geometry")[0]
            row = {
                "scope": "::".join(e.get("name") for e in (model, link, coll)),
                "entity_id": len(obs),
                "kind": kind.tag,
                "position_world_m": T[:3, 3].tolist(),
                "quaternion_world_wxyz": np.roll(q, 1).tolist(),
            }
            if kind.tag == "cylinder":
                row["axis_world"] = T[:3, 2].tolist()
                row["radius_m"] = float(kind.findtext("radius"))
                row["length_m"] = float(kind.findtext("length"))
                key = link.get("name").removesuffix("_link")
            else:
                row["normal_world"] = (
                    T[:3, :3] @ np.fromstring(kind.findtext("normal"), sep=" ")
                ).tolist()
                key = "ground"
            obs[key] = row
    return obs


def test_reference_geometry_matches_fixture(computed):
    assert runner.parsed(runner.PREFIX + json.dumps(computed)) == computed


@pytest.mark.parametrize(
    "field,bad",
    [
        ("axis_world", [0, 0, 1]),
        ("quaternion_world_wxyz", [1, 0, 0, 0]),
        ("position_world_m", [0, 0, 0]),
        ("radius_m", float("nan")),
        ("scope", "something::left_link::left_cylinder"),
    ],
)
def test_wheel_mutation_rejected(computed, field, bad):
    computed["left"][field] = bad
    with pytest.raises(ValueError):
        runner.validate(computed)


def test_duplicate_id_and_stale_tick_rejected(computed):
    duplicate = copy.deepcopy(computed)
    duplicate["ground"]["entity_id"] = duplicate["right"]["entity_id"]
    with pytest.raises(ValueError, match="distinct"):
        runner.validate(duplicate)
    computed["sim_time_ns"] -= 1
    with pytest.raises(ValueError, match="grid"):
        runner.validate(computed)


@pytest.mark.parametrize(
    "mode", ["absent", "repeated", "reported_error", "duplicate_key"]
)
def test_ambiguous_stream_rejected(computed, mode):
    line = runner.PREFIX + json.dumps(computed)
    logs = {
        "absent": "unrelated log",
        "repeated": f"{line}\n{line}",
        "reported_error": f"{line}\n{runner.ERROR}another failure",
        "duplicate_key": line.replace(
            '"iteration": 3', '"iteration": 3, "iteration": 3'
        ),
    }
    with pytest.raises(ValueError):
        runner.parsed(logs[mode])


def test_negative_controls_keep_wrong_scope_decoy(tmp_path, monkeypatch):
    fixture = runner.freeze_sources(tmp_path) / runner.WORLD.name
    seen = []

    def fake_server(world, build):
        xml = ET.parse(world)
        # A global name lookup would still see a right_cylinder in both runs.
        decoy = xml.find(".//link[@name='left_link']/collision[@name='right_cylinder']")
        assert decoy.find("geometry/sphere") is not None
        seen.append(world.stem)
        target = xml.find(
            ".//link[@name='right_link']/collision[@name='right_cylinder']"
        )
        if world.stem == "missing_right":
            assert target is None
            return runner.ERROR + "missing, ambiguous or unposed: right_cylinder"
        assert target is not None
        assert (
            xml.find(".//collision[@name='left_cylinder']/geometry/sphere") is not None
        )
        return runner.ERROR + "wheel is not a cylinder"

    monkeypatch.setattr(runner, "observe", fake_server)
    controls = runner.negative_controls(tmp_path, None, fixture)
    assert seen == ["wrong_shape", "missing_right"]
    assert all(
        c["world_sha256"] == runner.sha256(tmp_path / (c["case"] + ".sdf"))
        for c in controls
    )
