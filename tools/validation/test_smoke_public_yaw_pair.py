"""Synthetic position/orientation controls for the live harness. No simulator here."""

import hashlib
import importlib.util
import json
import math
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from test_smoke_public_moving_poses import fake_capture

P = Path(__file__).resolve().parents[1] / "environment-check/smoke-public-yaw-pair.py"
SPEC = importlib.util.spec_from_file_location("public_yaw", P)
m = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(m)


@pytest.mark.parametrize(
    "problem",
    [
        None,
        "timestamp",
        "position",
        "swapped_yaw",
        "wrong_sweep",
        "wrong_frame",
        "wrong_partition",
        "tilted_one_tick",
        "changed_scene",
        "zero_xy_at_one_tick",
        "copied_xyz",
    ],
)
def test_pair_end_to_end_with_synthetic_transport(monkeypatch, tmp_path, problem):
    calls, dirs, digests, partitions = [], [], [], []
    monkeypatch.setattr(m.moving, "versions", lambda *_: {"test_double": True})

    @contextmanager
    def child(cmd, env, log):
        if cmd[0] == "gz":
            assert cmd[:3] == ["gz", "sim", "-s"]
            scene = Path(cmd[-1])
            yaw = float(ET.parse(scene).findtext("./world/model/pose").split()[-1])
            # Both scenes have the same nonzero initial yaw, plus the command.
            assert math.degrees(yaw - 0.3) == pytest.approx(30 * len(calls))
            calls.append(yaw)
            dirs.append(log.parent)
            partitions.append(env["GZ_PARTITION"])
            yield SimpleNamespace(poll=lambda: None)
            if problem == "changed_scene":
                scene.write_bytes(scene.read_bytes() + b"<!-- changed after launch -->")
            return
        # Capture transport CLI must keep exact roster and the predeclared grid
        # even when nothing has arrived yet.
        opts = {
            flag: cmd[cmd.index(flag) + 1]
            for flag in [
                "--world",
                "--model",
                "--partition",
                "--samples",
                "--first-stamp-ns",
                "--last-stamp-ns",
                "--sample-period-ns",
                "--out",
                "--ready-path",
            ]
        }
        assert "--exact-links" in cmd
        assert (
            opts["--first-stamp-ns"],
            opts["--last-stamp-ns"],
            opts["--sample-period-ns"],
            opts["--samples"],
        ) == ("10000000", "320000000", "10000000", "32")
        assert (opts["--world"], opts["--model"], opts["--partition"]) == (
            m.moving.WORLD,
            m.moving.MODEL,
            partitions[-1],
        )
        capture = fake_capture(32, signed=True)
        capture["partition"] = partitions[-1]
        if problem == "wrong_frame":
            capture["frame"] = "model"
        if problem == "wrong_partition" and len(calls) == 2:
            capture["partition"] = partitions[0]
        theta = calls[-1] - 0.3
        if problem == "swapped_yaw":
            theta = math.pi / 6 - theta
        c, s = math.cos(theta), math.sin(theta)
        z = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        for i, frame in enumerate(capture["samples"]):
            frame["stamp_ns"] = (
                i + 1 + int(problem == "timestamp" and len(calls) == 2)
            ) * 10_000_000
            frame["time_s"] = frame["stamp_ns"] / 1e9
            for j, pose in enumerate(frame["poses"].values()):
                p = z @ np.array([0.1 + i * 0.003, j * -0.1, 1.2])
                if problem == "zero_xy_at_one_tick" and i == 12 and j == 1:
                    p[:2] = 0
                if problem == "copied_xyz" and j == 3:
                    p = z @ np.array([0.1 + i * 0.003, -0.2, 1.2])
                if problem == "position" and j == 3 and i == 13 and len(calls) == 2:
                    p[2] += 0.01
                r = Rotation.from_quat(pose["quat_xyzw"]).as_matrix()
                if (
                    problem == "tilted_one_tick"
                    and j == 2
                    and i == 16
                    and len(calls) == 2
                ):
                    r = Rotation.from_euler("x", 0.02).as_matrix() @ r
                pose.update(
                    xyz_m=p.tolist(),
                    quat_xyzw=Rotation.from_matrix(z @ r).as_quat().tolist(),
                )
            if problem == "wrong_sweep":
                frame["poses"]["right_cd"] = frame["poses"]["left_cd"]
        raw = Path(opts["--out"])
        raw.write_text(json.dumps(capture))
        digests.append(hashlib.sha256(raw.read_bytes()).hexdigest())
        Path(opts["--ready-path"]).write_text(
            json.dumps({"topic": m.moving.TOPIC, "registered": True})
        )
        yield SimpleNamespace(returncode=0, poll=lambda: 0)

    monkeypatch.setattr(m.moving, "child", child)
    monkeypatch.setattr(m.moving, "output", lambda *_: "data: true")
    out = tmp_path / "result.json"
    if problem in (
        "timestamp",
        "wrong_sweep",
        "wrong_frame",
        "wrong_partition",
        "changed_scene",
        "zero_xy_at_one_tick",
        "copied_xyz",
    ):
        assert m.main(["--out", str(out)]) == 1
        assert not out.exists()
    else:
        assert m.main(["--out", str(out)]) == int(problem is not None)
        report = json.loads(out.read_text())
        metrics = report["comparison"]
        assert report["passed"] == metrics["passed"] == (problem is None)
        assert len(calls) == 2 and len(set(partitions)) == 2
        assert metrics["sample_count"] == 32
        assert set(metrics["links"]) == m.moving.LINKS
        assert [x["capture_sha256"] for x in report["runs"]] == digests
        assert [x["partition"] for x in report["runs"]] == partitions
        assert report["composed_link_frame"] == "world"
        assert report["source_sha256"] == m.source_hashes()
        assert (
            report["runs"][0]["sdf_sha256"]
            == report["source_sha256"][m.moving.FIXTURE.name]
        )
        if problem == "tilted_one_tick":
            errors = [r["max_orientation_error_rad"] for r in metrics["links"].values()]
            assert max(errors) == pytest.approx(0.02)
            assert sum(not r["passed"] for r in metrics["links"].values()) == 1
        assert metrics["loop_closure_verified"] is False
        assert report["private_robot_or_closed_chain_acceptance"] is False
        assert "quat_xyzw" not in out.read_text() and len(out.read_bytes()) < 8000
        if problem == "position":
            errors = [r["max_position_error_m"] for r in metrics["links"].values()]
            assert max(errors) == pytest.approx(0.01)
            assert sum(not r["passed"] for r in metrics["links"].values()) == 1
        if problem == "swapped_yaw":
            assert all(
                r["max_orientation_error_rad"] == pytest.approx(math.pi / 3)
                for r in metrics["links"].values()
            )
        before = out.read_bytes()
        assert m.main(["--out", str(out)]) == 1 and out.read_bytes() == before
    assert all(not directory.exists() for directory in dirs)
