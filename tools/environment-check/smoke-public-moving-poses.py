#!/usr/bin/env python3
"""Calibrate live Gazebo Pose_V recording on a public, moving, open-tree fixture.

Starts its own paused Harmonic server, waits for an isolated, registered raw
subscriber and publisher, then starts physics through the world control service.
Only a compact report is retained. This is not a private robot / closure test.
"""

import argparse
import hashlib
import json
import math
import os
import platform
import re
import signal
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

import numpy as np
import scipy
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
CAPTURE = Path(__file__).with_name("capture-r42-gazebo-poses.py")
DECODER = ROOT / "tools/validation/r42_gazebo_poses.py"
FIXTURE = ROOT / "robot/simulation/worlds/pose-recorder-fixture.sdf"
WORLD, MODEL = "duk_pose_fixture_world", "duk_pose_fixture"
TOPIC = f"/world/{WORLD}/model/{MODEL}/pose"
LINKS = {f"{s}_{b}" for s in ("left", "right") for b in ("bc", "cd")}
MIN_EXCURSION = 0.001  # rad; instrument positive control only
SWEEP_SIGN = {"left": 1, "right": -1}  # fixture joint axes are both local +Y


def isolated_env(tmp):
    env = os.environ.copy()
    for k in (
        "GZ_RELAY",
        "IGN_RELAY",
        "IGN_PARTITION",
        "GZ_SIM_RESOURCE_PATH",
        "IGN_GAZEBO_RESOURCE_PATH",
        "GZ_SIM_SERVER_CONFIG_PATH",
    ):
        env.pop(k, None)
    # Keep the sourced vendor plugin/library paths, but no user config/cache
    # or globally networked transport. No includes or external meshes in SDF.
    env.update(
        HOME=str(tmp),
        GZ_HOMEDIR=str(tmp),
        GZ_IP="127.0.0.1",
        GZ_PARTITION=f"duk_pose_{uuid4().hex}",
        OPENBLAS_NUM_THREADS="1",
    )
    return env


def remaining(deadline):
    sec = deadline - time.monotonic()
    if sec <= 0:
        raise TimeoutError("moving pose smoke exceeded wall deadline")
    return sec


def output(cmd, env, deadline):
    proc = subprocess.run(
        cmd, env=env, timeout=remaining(deadline), capture_output=True, text=True
    )
    if proc.returncode:
        raise RuntimeError(f"{cmd[:2]} exited {proc.returncode}: {proc.stderr[-500:]}")
    return proc.stdout.strip()


def versions(env, deadline):
    if env.get("ROS_DISTRO") != "jazzy":
        raise ValueError("source the ROS Jazzy simulation environment")
    raw = output(["gz", "sim", "--version"], env, deadline)
    match = re.search(r"\bversion\s+(8\.(\d+)\.\d+)(?=\s|$)", raw, re.I)
    if not match or int(match[2]) < 14:
        raise ValueError(
            "requires Gazebo Harmonic Sim >=8.14 with configurable pose topic"
        )
    pkgs = ["ros-jazzy-gz-" + n + "-vendor" for n in ("sim", "transport", "msgs")]
    raw = output(
        [
            "dpkg-query",
            "-W",
            "-f=${Package}\\t${db:Status-Status}\\t${Version}\\n",
            *pkgs,
        ],
        env,
        deadline,
    )
    rows = [line.split("\t") for line in raw.splitlines()]
    if len(rows) != len(pkgs) or any(len(r) != 3 or r[1] != "installed" for r in rows):
        raise ValueError("expected installed Jazzy simulation vendor packages")
    packages = {name: version for name, _status, version in rows}
    if packages.keys() != set(pkgs) or not all(packages.values()):
        raise ValueError("expected installed Jazzy simulation vendor packages")
    return {
        "ros_environment": "jazzy",
        "gazebo_sim": match[1],
        "debian_packages": packages,
        "python": platform.python_version(),
        "numpy": np.__version__,
        "scipy": scipy.__version__,
    }


@contextmanager
def child(cmd, env, log):
    with log.open("xb") as stream:
        proc = subprocess.Popen(
            cmd,
            env=env,
            stdout=stream,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            yield proc
        finally:
            # Include subprocesses of gz's launcher even if the launcher itself exited.
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    proc.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    continue
            proc.wait(timeout=3)


def assert_running(proc, label, log):
    if proc.poll() is not None:
        with log.open("rb") as f:
            f.seek(max(0, log.stat().st_size - 1600))
            tail = f.read().decode("utf-8", errors="replace").strip()
        raise RuntimeError(f"{label} exited {proc.returncode}: {tail}")


def collect(
    tmp, env, samples, deadline, *, fixture=FIXTURE, window=None, raw_bytes=False
):
    ready, raw = tmp / "ready.json", tmp / "poses.json"
    srv_log, obs_log = tmp / "server.log", tmp / "observer.log"
    capture_cmd = [
        sys.executable,
        str(CAPTURE),
        "--world",
        WORLD,
        "--model",
        MODEL,
        "--partition",
        env["GZ_PARTITION"],
        "--samples",
        str(samples),
        "--timeout",
        str(min(300, remaining(deadline))),
        "--out",
        str(raw),
        "--ready-path",
        str(ready),
        "--exact-links",
    ]
    if window is not None:
        first, last, period = window
        capture_cmd.extend(
            [
                "--first-stamp-ns",
                str(first),
                "--last-stamp-ns",
                str(last),
                "--sample-period-ns",
                str(period),
            ]
        )
    # No -r: server starts paused. First and final discovery checkpoints and
    # actual motion are also checked by the capture process after this handshake.
    with (
        child(["gz", "sim", "-s", str(fixture)], env, srv_log) as server,
        child(capture_cmd, env, obs_log) as observer,
    ):
        while not ready.exists():
            assert_running(server, "server", srv_log)
            assert_running(observer, "observer before unpause", obs_log)
            time.sleep(min(remaining(deadline), 0.05))
        marker = json.loads(ready.read_text())
        if not (
            isinstance(marker, dict)
            and marker.keys() == {"topic", "registered"}
            and marker["topic"] == TOPIC
            and marker["registered"] is True
        ):
            raise ValueError("invalid subscriber readiness marker")
        response = output(
            [
                "gz",
                "service",
                "-s",
                f"/world/{WORLD}/control",
                "--reqtype",
                "gz.msgs.WorldControl",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                "5000",
                "--req",
                "pause: false",
            ],
            env,
            deadline,
        )
        if not re.fullmatch(r"data:\s*true", response):
            raise RuntimeError(
                f"world control did not acknowledge unpause: {response[:300]!r}"
            )
        while observer.poll() is None:
            assert_running(server, "server", srv_log)
            time.sleep(min(remaining(deadline), 0.05))
        if observer.returncode:
            assert_running(observer, "pose observer", obs_log)
        assert_running(server, "server", srv_log)
        data = raw.read_bytes()
        return data if raw_bytes else json.loads(data)


def aggregate(capture, partition, samples):
    expected = {
        "schema": "duk.gazebo.pose-capture.v1",
        "world": WORLD,
        "model": MODEL,
        "partition": partition,
        "pose_topic": TOPIC,
        "frame": "world",
        "message_type": "gz.msgs.Pose_V",
        "quaternion_order": "xyzw",
        "discovery": {
            "checkpoints": ["first_packet", "after_last_packet"],
            "matching_publishers_at_each_check": 1,
            "publisher_identity_verified": False,
            "delivery_completeness_verified": False,
        },
    }
    # JSON booleans and numbers have different meanings; Python equality
    # alone would treat e.g. matching_publishers=True as a count of one.
    observed_identity = {k: capture.get(k) for k in expected}
    if json.dumps(observed_identity, sort_keys=True) != json.dumps(
        expected, sort_keys=True
    ):
        raise ValueError("unexpected pose capture identity / discovery contract")
    frames = capture["samples"]
    if not 8 <= samples <= 128 or len(frames) != samples:
        raise ValueError("expected all requested pose samples")
    stamps = [f["stamp_ns"] for f in frames]
    if any(
        type(t) is not int
        or not 0 <= t < 2**63 * 1_000_000_000
        or type(f["time_s"]) not in (int, float)
        or f["time_s"] != t / 1_000_000_000
        for t, f in zip(stamps, frames, strict=True)
    ):
        raise ValueError("invalid observation stamps")
    deltas = [b - a for a, b in zip(stamps, stamps[1:])]
    if min(deltas) <= 0:
        raise ValueError("observation timestamps did not strictly increase")
    rotations = {"left": [], "right": []}
    for f in frames:
        if f["poses"].keys() != LINKS:
            raise ValueError("unexpected observed link roster")
        for side, r in rotations.items():
            pair = []
            for link in ("bc", "cd"):
                pose = f["poses"][f"{side}_{link}"]
                q, p = np.asarray(pose["quat_xyzw"]), np.asarray(pose["xyz_m"])
                if (
                    q.shape != (4,)
                    or p.shape != (3,)
                    or not np.isfinite(p).all()
                    or not np.isclose(np.linalg.norm(q), 1, atol=1e-6, rtol=0)
                ):
                    raise ValueError("invalid retained link transform")
                pair.append(Rotation.from_quat(q))
            r.append(pair[0].inv() * pair[1])  # reject common floating-base motion
    # Two disjoint sets of three support frames prevent a single spike or
    # quaternion sign flip from manufacturing one leg's angular excursion.
    steps = {
        side: [(a.inv() * b).as_rotvec() for a in r[:3] for b in r[-3:]]
        for side, r in rotations.items()
    }
    angles = {s: min(float(np.linalg.norm(v)) for v in vs) for s, vs in steps.items()}
    signed_sweep = {
        s: min(float(SWEEP_SIGN[s] * v[1]) for v in vs) for s, vs in steps.items()
    }
    # Magnitude alone would pass a duplicated, swapped or wrong-axis drive.
    # These fixture-specific *principal* rotations do not estimate a joint
    # velocity or certify unobserved turns between delivered packets.
    if not all(
        SWEEP_SIGN[s] * v[1] > max(MIN_EXCURSION, 0.95 * np.linalg.norm(v))
        for s, vs in steps.items()
        for v in vs
    ):
        raise ValueError(
            f"both open-tree joints must show supported, commanded relative motion: {signed_sweep}"
        )
    return {
        "schema": "duk.public.gazebo-moving-poses.v1",
        "fixture_kind": "public synthetic open tree",
        "observation": "raw Gazebo Transport Pose_V, world model and exactly four direct links",
        "pose_topic": TOPIC,
        "world": WORLD,
        "model": MODEL,
        "link_names": sorted(LINKS),
        "composed_link_frame": "world",
        "sample_count": samples,
        "first_stamp_ns": stamps[0],
        "last_stamp_ns": stamps[-1],
        "observed_min_step_ns": min(deltas),
        "observed_max_step_ns": max(deltas),
        "early_to_late_min_relative_rotation_rad": angles,
        "early_to_late_min_command_aligned_y_rotation_rad": signed_sweep,
        "minimum_required_rad": MIN_EXCURSION,
        "absolute_tick_coverage_verified": False,
        "publisher_identity_authenticated": False,
        "private_robot_or_closed_chain_acceptance": False,
    }


def run(out, samples, timeout):
    if not 8 <= samples <= 128 or not math.isfinite(timeout) or not 0 < timeout <= 300:
        raise ValueError("choose 8..128 samples and timeout in (0, 300] seconds")
    if not out.parent.is_dir() or os.path.lexists(out):
        raise ValueError("--out must be a new file in an existing directory")
    deadline = time.monotonic() + timeout
    with tempfile.TemporaryDirectory(prefix="duk-public-poses-") as d:
        tmp = Path(d)
        env = isolated_env(tmp)
        version = versions(env, deadline)
        data = aggregate(
            collect(tmp, env, samples, deadline), env["GZ_PARTITION"], samples
        )
        data.update(
            versions=version,
            source_sha256={
                p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                for p in (FIXTURE, CAPTURE, DECODER, Path(__file__))
            },
        )
    remaining(deadline)
    # The raw trace and native logs have been removed. Publish only a complete,
    # exclusive report; never silently replace an older run's evidence.
    with tempfile.NamedTemporaryFile("w", dir=out.parent) as f:
        json.dump(data, f, sort_keys=True, indent=2, allow_nan=False)
        f.write("\n")
        f.flush()
        os.link(f.name, out)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=32)
    parser.add_argument("--timeout", type=float, default=60)
    args = parser.parse_args(argv)
    try:
        run(args.out, args.samples, args.timeout)
    except (
        ValueError,
        OSError,
        RuntimeError,
        KeyError,
        subprocess.SubprocessError,
    ) as exc:
        print(f"No public moving-pose evidence published: {exc}", file=sys.stderr)
        return 1
    print(f"Saved public open-tree moving-pose aggregate: {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
