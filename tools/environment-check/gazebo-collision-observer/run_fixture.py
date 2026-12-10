#!/usr/bin/env python3
"""Build and exercise the public static Harmonic PostUpdate collision observer."""

import argparse
import hashlib
import json
import math
import os
import re
import signal
import subprocess
import tempfile
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
WORLD = HERE.parents[2] / "robot/simulation/worlds/public-collision-fixture.sdf"
PREFIX = "DUK_COLLISION_SNAPSHOT "
ERROR = "DUK_COLLISION_ERROR "
ATOL = 1e-8


def exact_keys(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("duplicate JSON keys")
    return obj


def check_vec(actual, expected):
    if not isinstance(actual, list) or len(actual) != len(expected):
        raise ValueError("incorrect vector dimension")
    if not all(
        type(a) in (int, float) and b - ATOL <= a <= b + ATOL
        for a, b in zip(actual, expected, strict=True)
    ):
        raise ValueError(f"measurement {actual!r} does not match {expected!r}")


def check_q(actual, expected):
    # q and -q encode the same rotation.
    try:
        check_vec(actual, expected)
    except ValueError:
        check_vec(actual, [-a for a in expected])


def validate_header(obs):
    if (
        obs["schema"] != "duk.gazebo.ecm-collision.v1"
        or obs["source"] != "PostUpdate.ECM"
        or obs["world"] != "duk_collision_bench"
        or not re.fullmatch(
            r"8\.[0-9]+\.[0-9]+(?:[-+][\w.-]+)?", obs["gz_sim_build_version"]
        )
    ):
        raise ValueError("unexpected schema, world or Gazebo build")
    tick, stamp = obs["iteration"], obs["sim_time_ns"]
    if (
        type(tick) is not int
        or not 1 <= tick <= 5
        or type(stamp) is not int
        or stamp != tick * 1_000_000
    ):
        raise ValueError("outside the fixed 1 ms unpaused simulation grid")
    entities = [obs[key]["entity_id"] for key in ("left", "right", "ground")]
    if len(set(entities)) != 3 or not all(type(i) is int and i > 0 for i in entities):
        raise ValueError("expected distinct collision entities")


def validate(obs):
    validate_header(obs)
    # Closed-form answers, independent of the fixture parser and plugin.
    h = math.sqrt(0.5)
    for side, pos, axis, quat, dims in [
        ("left", [0.50, 1.98, 0.93], [-1, 0, 0], [0, -h, 0, h], [0.13, 0.07]),
        ("right", [1.38, 1.95, 0.89], [1, 0, 0], [0.5] * 4, [0.11, 0.08]),
    ]:
        row = obs[side]
        if (
            row["scope"] != f"test_rig::{side}_link::{side}_cylinder"
            or row["kind"] != "cylinder"
        ):
            raise ValueError("wrong wheel scope or shape")
        check_vec(row["position_world_m"], pos)
        check_vec(row["axis_world"], axis)
        check_q(row["quaternion_world_wxyz"], quat)
        check_vec([row["radius_m"], row["length_m"]], dims)
    ground = obs["ground"]
    if (
        ground["scope"] != "test_ground::plane_link::support_plane"
        or ground["kind"] != "plane"
    ):
        raise ValueError("wrong ground scope or shape")
    check_vec(ground["position_world_m"], [0.2, 0.1, -0.075])
    check_vec(
        ground["normal_world"], [0, 0.3 * math.sqrt(3) - 0.4, 0.3 + 0.4 * math.sqrt(3)]
    )
    check_q(
        ground["quaternion_world_wxyz"],
        [math.cos(math.pi / 12), math.sin(math.pi / 12), 0, 0],
    )


def observe(world, build):
    env = os.environ.copy()
    env["GZ_PARTITION"] = f"duk_collision_{uuid.uuid4().hex}"
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.pathsep.join(
        filter(None, [str(build), env.get("GZ_SIM_SYSTEM_PLUGIN_PATH")])
    )
    # A bounded native server, isolated from existing ROS/Gazebo sessions.
    cmd = ["gz", "sim", "-s", "-r", "--iterations", "5", str(world)]
    proc = subprocess.Popen(
        cmd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        log, _ = proc.communicate(timeout=60)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.communicate()
        raise
    if proc.returncode != 0:
        raise RuntimeError(f"Gazebo exited {proc.returncode}:\n{log[-4000:]}")
    return log


def records(log, prefix):
    return [
        line.removeprefix(prefix)
        for line in log.splitlines()
        if line.startswith(prefix)
    ]


def read_observation(log):
    rows = records(log, PREFIX)
    if records(log, ERROR) or len(rows) != 1:
        raise ValueError(f"expected one live observer record:\n{log[-4000:]}")

    def reject_constant(value):
        raise ValueError(f"nonfinite JSON constant {value}")

    def finite_float(value):
        number = float(value)
        if not math.isfinite(number):
            raise ValueError("nonfinite JSON number")
        return number

    return json.loads(
        rows[0],
        object_pairs_hook=exact_keys,
        parse_constant=reject_constant,
        parse_float=finite_float,
    )


def parsed(log):
    obj = read_observation(log)
    validate(obj)
    return obj


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def freeze_sources(tmp):
    # Build and run exactly the bytes we hash, not a mutable working checkout.
    src = tmp / "src"
    src.mkdir()
    for path in (WORLD, HERE / "CMakeLists.txt", HERE / "CollisionObserver.cc"):
        (src / path.name).write_bytes(path.read_bytes())
    return src


def negative_controls(tmp, build, fixture):
    passed = []
    for case, message in [
        ("wrong_shape", "wheel is not a cylinder"),
        ("missing_right", "missing, ambiguous or unposed: right_cylinder"),
    ]:
        xml = ET.parse(fixture)
        target = "left_cylinder" if case == "wrong_shape" else "right_cylinder"
        collision = xml.find(
            f"./world/model[@name='test_rig']/link[@name='{target.split('_')[0]}_link']"
            f"/collision[@name='{target}']"
        )
        if collision is None:
            raise ValueError("test fixture scope changed")
        if case == "wrong_shape":
            geom = collision.find("geometry")
            geom.clear()
            ET.SubElement(ET.SubElement(geom, "sphere"), "radius").text = "0.13"
        else:
            collision.set("name", "renamed_collision")
        world = tmp / f"{case}.sdf"
        xml.write(world)
        log = observe(world, build)
        # No marker, an unrelated startup failure, or success is not a rejection.
        if records(log, PREFIX) or records(log, ERROR) != [message]:
            raise RuntimeError(
                f"negative control {case} did not fail as expected:\n{log[-4000:]}"
            )
        passed.append(
            {"case": case, "world_sha256": sha256(world), "observed_rejection": message}
        )
    return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--camber-out", type=Path, help="Also qualify the three signed-camber worlds"
    )
    args = parser.parse_args()
    out = args.out
    if args.camber_out and (
        args.camber_out.exists() or args.camber_out.resolve() == out.resolve()
    ):
        raise FileExistsError(
            f"camber evidence needs a fresh, distinct path: {args.camber_out}"
        )
    if out.exists():
        raise FileExistsError(f"refusing to replace prior evidence: {out}")
    with tempfile.TemporaryDirectory(prefix="duk-collision-") as name:
        tmp = Path(name)
        build = tmp / "build"
        src = freeze_sources(tmp)
        fixture = src / WORLD.name
        sources = {p.name: sha256(p) for p in [*src.iterdir(), Path(__file__)]}
        subprocess.run(
            ["cmake", "-S", str(src), "-B", str(build)], check=True, timeout=90
        )
        subprocess.run(["cmake", "--build", str(build), "-j2"], check=True, timeout=180)
        data = {
            "schema": "duk.public-collision-calibration.v1",
            "limits": "Static public ECM calibration only; not DART shape introspection, contact, robot CAD or dynamics.",
            "observation": parsed(observe(fixture, build)),
            "negative_controls": negative_controls(tmp, build, fixture),
            "source_sha256": sources,
            "plugin_sha256": sha256(build / "libduk_collision_observer.so"),
            "absolute_tolerance": ATOL,
        }
        write_report(out, data)
        print(f"Public static ECM collision calibration passed: {out}")
        if args.camber_out:
            import sys

            from camber_study import study

            report = study(tmp, build, fixture, sources, sys.modules[__name__])
            write_report(args.camber_out, report)
            if not report["accepted"]:
                raise ValueError(
                    f"static signed-camber geometry rejected: {args.camber_out}"
                )
            print(f"Public static ECM signed-camber geometry passed: {args.camber_out}")


def write_report(out, data):
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("x") as f:
        f.write(json.dumps(data, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
