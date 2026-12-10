"""Offline oracle and fail-closed tests; these do not run the Gazebo server."""

import copy
import importlib.util
import json
import subprocess
import sys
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


def computed_from_world(path):
    """Reference from SDF via SciPy homogeneous matrices, NOT runtime evidence."""
    world = ET.parse(path).find("world")
    obs = {
        "schema": "duk.gazebo.ecm-collision.v1",
        "source": "PostUpdate.ECM",
        "world": world.get("name"),
        "gz_sim_build_version": "8.15.0",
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


@pytest.fixture
def computed():
    return computed_from_world(runner.WORLD)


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


CAMBER_SPEC = importlib.util.spec_from_file_location(
    "duk_camber_study", Path(__file__).with_name("camber_study.py")
)
camber = importlib.util.module_from_spec(CAMBER_SPEC)
CAMBER_SPEC.loader.exec_module(camber)


def camber_observation(tmp_path, degrees):
    world = tmp_path / f"signed{degrees}.sdf"
    camber.write_world(runner.WORLD, world, degrees)
    return computed_from_world(world)


@pytest.mark.parametrize("degrees", [-10, 0, 10])
def test_signed_controls_against_explicit_transformed_rings(tmp_path, degrees):
    obs = camber_observation(tmp_path, degrees)
    parsed = runner.read_observation(runner.PREFIX + json.dumps(obs))
    scored = camber.score(parsed, degrees, runner)
    plane_point = np.asarray(obs["ground"]["position_world_m"])
    normal = np.asarray(obs["ground"]["normal_world"])
    for side in ("left", "right"):
        row = obs[side]
        center = np.array(row["position_world_m"])
        rot = Rotation.from_quat(np.roll(row["quaternion_world_wxyz"], -1))
        r, h = row["radius_m"], row["length_m"] / 2
        phi = np.arange(64) * (2 * np.pi / 64)
        # Independent surface oracle: project transformed points from both end
        # rings and the mid ring. For this tilt the exact minimum is sampled.
        rings = {}
        for z in (-h, 0.0, h):
            local = np.column_stack((r * np.cos(phi), r * np.sin(phi), np.full(64, z)))
            rings[z] = float(np.min((center + rot.apply(local) - plane_point) @ normal))
        answer = scored["wheels"][side]
        assert answer["inferred_disk_gap_m"] == pytest.approx(rings[0], abs=1e-14)
        gap = min(rings.values())
        assert answer["inferred_cylinder_gap_m"] == pytest.approx(gap, abs=1e-14)
        ends = [z for z in (-h, h) if abs(rings[z] - gap) <= 1e-14]
        assert answer["nominal_axial_support_interval_m"] == [min(ends), max(ends)]
    contrast = scored["narrow_minus_wide_gap_m"]
    assert contrast == pytest.approx(0.0 if not degrees else 0.00520944533, abs=1e-10)


@pytest.mark.parametrize(
    "path,value",
    [
        (("ground", "normal_world"), [0.0, 0.0, 1.0]),
        (("ground", "position_world_m"), [0.2, -0.3, 0.5]),
        (("left", "axis_world"), [0.0, 1.0, 0.0]),
        (("left", "position_world_m"), [0.0, -0.385, 0.55]),
        (("left", "kind"), "sphere"),
        (("left", "scope"), "test_rig::right_link::left_cylinder"),
        (("right", "radius_m"), 0.11),
        (("right", "length_m"), 0.02),
        (("right", "length_m"), False),
        (("right", "length_m"), 10**500),
        (("right", "quaternion_world_wxyz"), [1.0, 0.0, 0.0, 0.0]),
        (("gz_sim_build_version",), "8.14.0"),
        (("world",), "decoy_world"),
        (("sim_time_ns",), 0),
    ],
)
def test_camber_bad_or_wrong_inputs_rejected(tmp_path, path, value):
    obs = camber_observation(tmp_path, 10)
    obj = obs if len(path) == 1 else obs[path[0]]
    obj[path[-1]] = value
    with pytest.raises(ValueError):
        camber.score(obs, 10, runner)


@pytest.mark.parametrize("degrees", [0, 10])
def test_negative_camber_observation_cannot_qualify_another_pose(tmp_path, degrees):
    obs = camber_observation(tmp_path, -10)
    with pytest.raises(ValueError):
        camber.score(obs, degrees, runner)


@pytest.mark.parametrize("value", ["NaN", "Infinity", "1e309", "-Infinity"])
def test_nonfinite_native_json_rejected_before_archiving(value):
    with pytest.raises(ValueError):
        runner.read_observation(runner.PREFIX + '{"value":' + value + "}")


@pytest.mark.parametrize("wrong", [None, "camber_plus10"])
def test_suite_retains_real_parse_contract_even_on_rejection(
    tmp_path, monkeypatch, wrong
):
    seen = []

    def fake_server(world, _build):
        seen.append(world.stem)
        obs = computed_from_world(world)
        if world.stem == wrong:
            obs["right"]["length_m"] = 0.01
        return runner.PREFIX + json.dumps(obs)

    monkeypatch.setattr(runner, "observe", fake_server)
    plugin = tmp_path / "libduk_collision_observer.so"
    plugin.write_bytes(b"test-only")
    report = camber.study(tmp_path, tmp_path, runner.WORLD, {}, runner)
    assert seen == ["camber_minus10", "camber_zero", "camber_plus10"]
    assert report["accepted"] is (wrong is None)
    for name in seen:
        case = report["cases"][name]
        assert case["world_sha256"] == runner.sha256(tmp_path / (name + ".sdf"))
        assert case["accepted"] is (name != wrong)
        assert ("inference" in case) is (name != wrong)
        assert case["observation"]["right"]["length_m"] == (
            0.01 if name == wrong else 0.08
        )
    assert len({case["world_sha256"] for case in report["cases"].values()}) == 3


@pytest.mark.parametrize("failed", ["exit", "timeout", "unavailable"])
def test_mixed_native_process_failure_preserves_prior_observations(
    tmp_path, monkeypatch, failed
):
    def fake_server(world, _build):
        if world.stem == "camber_zero":
            if failed == "timeout":
                raise subprocess.TimeoutExpired(["fake-server"], 60)
            if failed == "exit":
                raise RuntimeError("nonzero exit; arbitrary server output")
            raise FileNotFoundError("unavailable")
        return runner.PREFIX + json.dumps(computed_from_world(world))

    monkeypatch.setattr(runner, "observe", fake_server)
    (tmp_path / "libduk_collision_observer.so").write_bytes(b"test-only")
    report = camber.study(tmp_path, tmp_path, runner.WORLD, {}, runner)
    assert report["accepted"] is False
    for name, case in report["cases"].items():
        if name == "camber_zero":
            assert case["accepted"] is False
            assert case["rejection"].startswith("native run failed:")
            assert "observation" not in case and "inference" not in case
        else:
            assert case["accepted"] is True and "observation" in case


def test_cli_preserves_rejected_series_and_fails(tmp_path, monkeypatch):
    # Exercise the command orchestration only; this server and build are fake.
    out = tmp_path / "baseline.json"
    tilted = tmp_path / "camber.json"
    monkeypatch.setattr(
        sys, "argv", ["fixture", "--out", str(out), "--camber-out", str(tilted)]
    )
    monkeypatch.setitem(sys.modules, "camber_study", camber)
    monkeypatch.setitem(sys.modules, runner.__name__, runner)

    def fake_build(cmd, **kwargs):
        if cmd[1] == "--build":
            d = Path(cmd[2])
            d.mkdir()
            (d / "libduk_collision_observer.so").write_bytes(b"test-only")

    def fake_server(world, _build):
        if world.stem == "camber_zero":
            raise RuntimeError("fake exit")
        return runner.PREFIX + json.dumps(computed_from_world(world))

    monkeypatch.setattr(runner.subprocess, "run", fake_build)
    monkeypatch.setattr(runner, "negative_controls", lambda *_: [])
    monkeypatch.setattr(runner, "observe", fake_server)
    with pytest.raises(ValueError, match="signed-camber geometry rejected"):
        runner.main()
    assert (
        json.loads(out.read_text())["schema"] == "duk.public-collision-calibration.v1"
    )
    report = json.loads(tilted.read_text())
    assert report["accepted"] is False
    assert report["cases"]["camber_plus10"]["accepted"] is True
