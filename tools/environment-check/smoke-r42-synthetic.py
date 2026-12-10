#!/usr/bin/env python3
"""Run the public synthetic R42 pipeline smoke in a sourced DUK simulation overlay.

This Linux integration test uses actual ROS 2 Jazzy and Gazebo Harmonic.
It never takes a CAD path and cannot qualify private CAD or robot dynamics.
"""

import argparse
import hashlib
import json
import math
import os
import re
import secrets
import signal
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager
from importlib import import_module
from pathlib import Path
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[2]
GENERATOR = ROOT / "tools/validation/generate_r42_smoke_fixture.py"
VERIFIER = ROOT / "tools/environment-check/verify-r42-gazebo.py"


def preflight():
    if os.environ.get("ROS_DISTRO") != "jazzy":
        raise RuntimeError(
            "Source ROS 2 Jazzy and the freshly built DUK overlay first."
        )
    for module, package in [
        ("gz.msgs10.clock_pb2", "ros-jazzy-gz-msgs-vendor"),
        ("gz.transport13", "ros-jazzy-gz-transport-vendor"),
    ]:
        try:
            import_module(module)
        except ImportError as exc:
            raise RuntimeError(
                f"Cannot import {module} for this Python: {exc}. "
                f"Check the sourced Jazzy overlay and {package} Python bindings."
            ) from exc
    from ament_index_python.packages import get_package_share_directory

    from duk_description import r42

    src = ROOT / "robot/software/ros2_ws/src"
    launch = Path(get_package_share_directory("duk_gazebo")) / "launch/r42.launch.py"
    for installed, current in [
        (launch, src / "duk_gazebo/launch/r42.launch.py"),
        (Path(r42.__file__), src / "duk_description/duk_description/r42.py"),
    ]:
        if installed.read_bytes() != current.read_bytes():
            raise RuntimeError(
                f"Stale installed module {installed}; rebuild the DUK overlay."
            )
    version = subprocess.check_output(["gz", "sim", "--version"], text=True, timeout=10)
    match = re.search(r"\bversion\s+(8\.\d+\.\d+)\b", version, re.IGNORECASE)
    if not match:
        raise RuntimeError(
            f"Expected active Gazebo Sim 8 (Harmonic); got {version.strip()!r}"
        )
    return match.group(1)


def smoke_env(run_dir):
    env = os.environ.copy()
    for key in (
        "ROS_LOCALHOST_ONLY",
        "ROS_STATIC_PEERS",
        "ROS_DISCOVERY_SERVER",
        "GZ_RELAY",
        "IGN_RELAY",
        "FASTRTPS_DEFAULT_PROFILES_FILE",
        "FASTDDS_DEFAULT_PROFILES_FILE",
        "FASTDDS_ENVIRONMENT_FILE",
    ):
        env.pop(key, None)
    env.update(
        ROS_DOMAIN_ID=str(10 + secrets.randbelow(90)),
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        SKIP_DEFAULT_XML="1",
        ROS_LOG_DIR=str(run_dir / "ros-logs"),
        GZ_PARTITION=f"duk_synthetic_{uuid4().hex}",
        GZ_IP="127.0.0.1",
    )
    return env


@contextmanager
def owned_process(cmd, env, *, stdout):
    process = subprocess.Popen(cmd, env=env, stdout=stdout, start_new_session=True)
    try:
        yield process
    finally:
        # ros2 launch may already have exited; its Gazebo/bridge children
        # still belong to this run's process group. Never kill by name.
        try:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                pass
        except ProcessLookupError:
            pass
        finally:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait(timeout=3)


def verifier_budget(timeout):
    # The verifier starts its own timer *after* initialization. Leave room for
    # startup and its error/cleanup path; a stalled native call still needs
    # the independent hard wall-clock limit in supervise().
    budget = timeout - min(5.0, timeout * 0.2)
    if not 0 < budget < timeout:
        raise ValueError("Timeout cannot represent distinct inner and outer deadlines")
    return budget


def run_snapshot(world, result):
    # These are files in this invocation's fresh temporary directory. They
    # distinguish launch preparation from later observation, not a live pass.
    prepared = any(p.is_file() for p in world.glob("r42-static-*/r42.world.sdf"))
    return f"world_file_prepared={prepared}, verifier_file_present={result.is_file()}"


def supervise(launch, verify, env, timeout, cancelled, snapshot=None):
    deadline = time.monotonic() + timeout
    with (
        owned_process(launch, env, stdout=sys.stderr) as server,
        owned_process(verify, env, stdout=subprocess.DEVNULL) as verifier,
    ):

        def check_window():
            if cancelled():
                raise InterruptedError("Synthetic run cancelled")
            if time.monotonic() < deadline:
                return
            detail = (
                f"hard watchdog after {timeout:g}s: launch_exit={server.poll()!r}, "
                f"verifier_exit={verifier.poll()!r} (None=not exited)"
            )
            if snapshot is not None:
                try:
                    detail += f", {snapshot()}"
                except OSError:
                    # A missing/inaccessible diagnostic cannot replace the
                    # actual timeout or expose an arbitrary local pathname.
                    detail += ", file_snapshot_unavailable"
            # Print before cleanup signals can create a misleading traceback.
            print(f"Watchdog before cleanup: {detail}", file=sys.stderr, flush=True)
            raise TimeoutError(f"{detail}; no result accepted")

        while True:
            check_window()
            if server.poll() is not None:
                raise RuntimeError(
                    f"ROS launch exited early (code {server.returncode})"
                )
            if verifier.poll() is not None:
                if verifier.returncode:
                    raise RuntimeError(
                        f"Live verifier failed (code {verifier.returncode})"
                    )
                if server.poll() is not None:
                    raise RuntimeError("ROS launch exited before verification finished")
                # Polls and process scheduling can cross the deadline before
                # we observe successful completion, even after a timely loop entry.
                check_window()
                return
            time.sleep(0.05)


def check_evidence(evidence, source):
    """Reject a bare verdict: a deliverable must carry the measured observables."""
    if (
        not isinstance(evidence, dict)
        or evidence.get("result") != "pass"
        or evidence.get("source_urdf_sha256") != source
    ):
        raise ValueError(
            "Verifier result is missing or does not match the generated fixture"
        )
    world = "duk_r42_world"
    observables = {
        "world": world,
        "model": "duk_r42",
        "scene_service": f"/world/{world}/scene/info",
        "gazebo_clock_topic": f"/world/{world}/clock",
        "reference_tf_edges": 9,
        "cad_visual_meshes": 9,
    }
    if any(evidence.get(k) != v for k, v in observables.items()):
        raise ValueError(
            "Incomplete or incorrect synthetic scene, mesh, or reference TF evidence"
        )
    stamps = evidence.get("clock_samples_ns")
    if (
        not isinstance(stamps, list)
        or len(stamps) < 2
        or any(type(t) is not int or t < 0 for t in stamps)
        or any(b <= a for a, b in zip(stamps, stamps[1:]))
    ):
        raise ValueError("Missing or nonadvancing synthetic clock evidence")
    error = evidence.get("max_reference_link_origin_error_m")
    tol = evidence.get("position_tolerance_m")
    if (
        type(error) not in (float, int)
        or type(tol) not in (float, int)
        or not 0 < tol <= 1e-6
        or not 0 <= error <= tol
    ):
        raise ValueError("Missing or out-of-tolerance synthetic link position evidence")


def run(timeout, cancelled):
    version = preflight()
    print("SYNTHETIC PIPELINE ONLY: no private robot CAD or dynamics.", file=sys.stderr)
    with tempfile.TemporaryDirectory(prefix="duk-synthetic-smoke-") as tmp:
        here = Path(tmp)
        cad = here / "synthetic-cad"
        env = smoke_env(here)
        try:
            subprocess.run(
                [sys.executable, str(GENERATOR), str(cad)],
                env=env,
                stdout=sys.stderr,
                check=True,
                timeout=15,
            )
        except subprocess.TimeoutExpired as exc:
            raise TimeoutError(
                "Synthetic fixture initialization timed out; live stack not started"
            ) from exc
        if not (cad / "SYNTHETIC_FIXTURE").is_file():
            raise ValueError("Missing synthetic source marker")
        source = hashlib.sha256((cad / "fixture-tree.urdf").read_bytes()).hexdigest()
        raw = here / "verifier-result.json"
        if cancelled():
            raise InterruptedError("Synthetic run cancelled")
        supervise(
            [
                "ros2",
                "launch",
                "duk_gazebo",
                "r42.launch.py",
                "gui:=false",
                "mode:=static",
                f"cad_dir:={cad}",
                f"output_dir:={here / 'world'}",
            ],
            [
                sys.executable,
                str(VERIFIER),
                "--cad-dir",
                str(cad),
                "--timeout",
                str(verifier_budget(timeout)),
                "--out",
                str(raw),
            ],
            env,
            timeout,
            cancelled,
            snapshot=lambda: run_snapshot(here / "world", raw),
        )
        evidence = json.loads(raw.read_text(encoding="utf-8"))
        check_evidence(evidence, source)
        return {
            **evidence,
            "scope": "Live ROS/Gazebo static pipeline with public synthetic geometry only",
            "fixture_kind": "synthetic",
            "private_r42_acceptance": False,
            "gazebo_sim_version": version,
            "ros_distro": "jazzy",
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--timeout",
        type=float,
        default=60,
        help="hard wall-clock limit for live observation (excludes setup and process cleanup), seconds",
    )
    parser.add_argument(
        "--out", type=Path, help="fresh path for synthetic-only JSON on success"
    )
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    if args.out is not None and args.out.exists():
        parser.error("--out already exists; choose a fresh evidence path")
    interrupted = False

    def cancel(signum, frame):
        nonlocal interrupted
        interrupted = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, cancel)
    try:
        report = run(args.timeout, lambda: interrupted)
        if interrupted:
            raise InterruptedError("Synthetic run cancelled")
        payload = json.dumps(report, indent=2, allow_nan=False)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            with args.out.open("x", encoding="utf-8") as stream:
                stream.write(payload + "\n")
        print(payload)
    except (
        ImportError,
        OSError,
        ValueError,
        RuntimeError,
        subprocess.SubprocessError,
    ) as exc:
        print(f"Synthetic pipeline did not pass: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
