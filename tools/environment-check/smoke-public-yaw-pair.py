#!/usr/bin/env python3
"""Check four moving world-from-link poses under a commanded +30° world yaw.

Only a public, contact-free, open-tree fixture is simulated. Neither engine
equivalence nor robot dynamics, contact, controller or loop closure is tested.
"""

import argparse
import hashlib
import importlib.util
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from itertools import combinations
from pathlib import Path

HERE = Path(__file__).resolve().parent
VALIDATION = HERE.parent / "validation"
sys.path.insert(0, str(VALIDATION))
import generate_pose_recorder_yaw_pair as generator  # noqa: E402
import r42_yaw_trajectory as comparator  # noqa: E402

_mod = importlib.util.spec_from_file_location(
    "duk_smoke_moving_poses", HERE / "smoke-public-moving-poses.py"
)
moving = importlib.util.module_from_spec(_mod)
_mod.loader.exec_module(moving)

# Independently frozen using the preceding real moving-pose recorder calibration;
# never infer a start, phase, tolerance or alignment from the evaluated pair.
FIRST_NS, LAST_NS, PERIOD_NS = 10_000_000, 320_000_000, 10_000_000
SAMPLES = 1 + (LAST_NS - FIRST_NS) // PERIOD_NS
POSITION_LIMIT_M = 1e-6
ATTITUDE_LIMIT_RAD = 1e-6


def file_sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source_hashes():
    return {
        p.name: file_sha(p)
        for p in (
            moving.FIXTURE,
            moving.CAPTURE,
            moving.DECODER,
            Path(moving.__file__),
            Path(__file__),
            Path(generator.__file__),
            Path(comparator.__file__),
            VALIDATION / "r42_motion_metrics.py",
            VALIDATION / "r42_pose_replay.py",
        )
    }


def position_witness(capture):
    """Reject a vacuous xy channel, even if both runs share the defect."""
    minimum_chord = minimum_separation = math.inf
    for sample in capture["samples"]:
        points = [pose["xyz_m"] for pose in sample["poses"].values()]
        # Displacement from 30° about world Z. All four links of the pinned
        # fixture are off-axis and distinct, at every evaluated tick.
        for p in points:
            minimum_chord = min(
                minimum_chord, 2 * math.sin(math.pi / 12) * math.hypot(*p[:2])
            )
        for a, b in combinations(points, 2):
            minimum_separation = min(minimum_separation, math.dist(a, b))
    if min(minimum_chord, minimum_separation) <= 4 * POSITION_LIMIT_M:
        raise ValueError("unresolved yaw lever arm or coincident link positions")
    return {
        "minimum_yaw_chord_m": minimum_chord,
        "minimum_link_separation_m": minimum_separation,
    }


def make_spec(base, turned):
    if base == turned:
        raise ValueError("two distinct isolated partitions required")
    return {
        "schema": comparator.SPEC_SCHEMA,
        "world": moving.WORLD,
        "model": moving.MODEL,
        "source_kind": "declared_gazebo_capture",
        "baseline_partition": base,
        "rotated_partition": turned,
        "first_stamp_ns": FIRST_NS,
        "last_stamp_ns": LAST_NS,
        "sample_period_ns": PERIOD_NS,
        "yaw_offset_deg": 30,
        "max_position_error_m": POSITION_LIMIT_M,
        "max_orientation_error_rad": ATTITUDE_LIMIT_RAD,
    }


def run(out, timeout):
    if not math.isfinite(timeout) or not 0 < timeout <= 300:
        raise ValueError("choose a timeout in (0, 300] seconds for the entire pair")
    if not out.parent.is_dir() or os.path.lexists(out):
        raise ValueError("--out must be a new file in an existing directory")
    deadline = time.monotonic() + timeout
    with tempfile.TemporaryDirectory(prefix="duk-public-yaw-") as d:
        root = Path(d)
        dirs = [root / name for name in ("baseline", "rotated")]
        for run_dir in dirs:
            run_dir.mkdir()
        envs = [moving.isolated_env(path) for path in dirs]
        spec = make_spec(*(env["GZ_PARTITION"] for env in envs))
        source = source_hashes()
        version = moving.versions(envs[0], deadline)
        scenes_dir = root / "scenes"
        manifest = json.loads(generator.generate(scenes_dir).read_text())
        if (
            manifest["world"] != moving.WORLD
            or manifest["model"] != moving.MODEL
            or manifest["source_sha256"] != source[moving.FIXTURE.name]
        ):
            raise ValueError(
                "generated manifest disagrees with the pinned world/model/source"
            )
        captures, inputs = [], []
        for path, env, scene, degrees in zip(
            dirs, envs, manifest["scenes"], (0, 30), strict=True
        ):
            sdf = scenes_dir / scene["sdf"]
            digest = file_sha(sdf)
            if (
                scene["world_yaw_offset_deg"] != degrees
                or sdf.name != f"yaw-{degrees:03}.sdf"
                or (degrees == 0 and digest != source[moving.FIXTURE.name])
                or digest != scene["sha256"]
            ):
                raise ValueError("generated scene disagrees with the yaw contract")
            raw = moving.collect(
                path,
                env,
                SAMPLES,
                deadline,
                fixture=sdf,
                raw_bytes=True,
                window=(
                    spec["first_stamp_ns"],
                    spec["last_stamp_ns"],
                    spec["sample_period_ns"],
                ),
            )
            if file_sha(sdf) != digest:
                raise ValueError("generated scene changed during capture")
            capture = json.loads(raw)
            # A fixed post-startup delta by itself can't detect a copied drive
            # channel. Keep the independent, signed two-hinge motion control.
            check = moving.aggregate(capture, env["GZ_PARTITION"], SAMPLES)
            inputs.append(
                {
                    "yaw_offset_deg": degrees,
                    "sdf_sha256": digest,
                    "capture_sha256": hashlib.sha256(raw).hexdigest(),
                    "partition": env["GZ_PARTITION"],
                    **position_witness(capture),
                    "minimum_command_aligned_sweep_rad": check[
                        "early_to_late_min_command_aligned_y_rotation_rad"
                    ],
                }
            )
            captures.append(capture)
        result = comparator.compare(*captures, spec)
        if source_hashes() != source:
            raise ValueError("reviewed source changed during capture")
        report = {
            "schema": "duk.public.gazebo-yaw-pair.v1",
            "scope": "Public open-tree Gazebo Transport coordinate consistency at sampled ticks only; not physical or closed-chain robot validation.",
            "passed": result["passed"],
            "versions": version,
            "world": moving.WORLD,
            "model": moving.MODEL,
            "pose_topic": moving.TOPIC,
            "composed_link_frame": "world",
            "distinct_local_partitions": True,
            "source_sha256": source,
            "runs": inputs,
            "comparison": result,
            "unsampled_motion_verified": False,
            "absolute_pose_accuracy_verified": False,
            "private_robot_or_closed_chain_acceptance": False,
        }
    moving.remaining(deadline)
    with tempfile.NamedTemporaryFile("w", dir=out.parent) as stream:
        json.dump(report, stream, sort_keys=True, indent=2, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.link(stream.name, out)
    return report["passed"]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=120)
    args = parser.parse_args(argv)
    try:
        passed = run(args.out, args.timeout)
    except (
        ValueError,
        OSError,
        RuntimeError,
        KeyError,
        subprocess.SubprocessError,
    ) as exc:
        print(f"No public yaw-pair report published: {exc}", file=sys.stderr)
        return 1
    print(
        f"Public four-link yaw consistency {'PASS' if passed else 'FAIL'}: {args.out}"
    )
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
