#!/usr/bin/env python3
"""Exercise public native contact detection and positive-only transport separately."""

import argparse
import gzip
import hashlib
import json
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
END = 120_000_000
TOPICS = {
    "/duk_touchdown/contact": "gz.msgs.Contacts",
    "/model/wheel/pose": "gz.msgs.Pose_V",
}
NAMES = {"ECM": "ecm", "CONTACT": "contacts", "POSE": "poses"}
SOURCE_NAMES = (
    "CMakeLists.txt",
    "TouchdownObserver.cc",
    "world.sdf",
    "run_fixture.py",
    "touchdown_gate.py",
)
TRIALS = tuple(
    (f"{label}_{dt // 1000}us", dt, width, off)
    for dt in (1_000_000, 500_000)
    for label, width, off in (
        ("narrow", 0.02, False),
        ("wide", 0.08, False),
        ("offset", 0.08, True),
    )
)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def world_bytes(template, dt, width, off):
    xml = ET.fromstring(template)
    xml.find("world/physics/max_step_size").text = str(dt / 1e9)
    wheel = xml.find("world/model[@name='wheel']/link")
    wheel.find("collision/geometry/cylinder/length").text = str(width)
    # A uniform 1-kg solid cylinder, principal inertia in its cylinder axes.
    for key in ("ixx", "iyy"):
        wheel.find("inertial/inertia/" + key).text = str((3 * 0.12**2 + width**2) / 12)
    if off:
        xml.find("world/model[@name='ground']/pose").text = "3 0 -0.05 0 0 0"
    return ET.tostring(xml, encoding="utf-8", xml_declaration=True)


def exact(pairs):
    data = dict(pairs)
    if len(pairs) != len(data):
        raise ValueError("duplicate JSON field")
    return data


def finite(s):
    x = float(s)
    if not math.isfinite(x):
        raise ValueError("nonfinite JSON number")
    return x


def parse(line):
    return json.loads(
        line, object_pairs_hook=exact, parse_constant=finite, parse_float=finite
    )


def decode(log):
    rows = {v: [] for v in NAMES.values()}
    ready = []
    for line in log.splitlines():
        if line.startswith("DUK_TOUCHDOWN_"):
            kind, sep, payload = line.removeprefix("DUK_TOUCHDOWN_").partition(" ")
            if kind == "ERROR":
                raise ValueError(f"observer error: {payload[:500]}")
            if not sep or kind not in {*NAMES, "SUBSCRIBED"}:
                raise ValueError("unrecognized observer record")
            if kind == "SUBSCRIBED":
                ready.append(parse(payload))
            else:
                rows[NAMES[kind]].append(parse(payload))
    if ready != [{"contact": "/duk_touchdown/contact", "pose": "/model/wheel/pose"}]:
        raise ValueError("missing/duplicate observer registration")
    return rows


def completed_rows(log):
    # Inspect only complete records while a writer is active; decode the entire
    # final log strictly after the server has stopped.
    return decode(log[: log.rfind("\n") + 1])


def routes(node):
    status = {}
    for topic, expected in TOPICS.items():
        pubs, subs = node.topic_info(topic)
        if (
            len(pubs) != 1
            or len(subs) != 1
            or any(p.msg_type_name != expected for p in (*pubs, *subs))
        ):
            return None
        status[topic] = {
            "type": expected,
            "publishers": len(pubs),
            "subscribers": len(subs),
        }
    return status


def control(logfile, dt, receipt):
    # Fresh process: gz-transport reads its unique GZ_PARTITION on initialization.
    from gz.transport13 import Node

    node = Node()
    deadline = time.monotonic() + 24
    prior = None
    while time.monotonic() < deadline:
        log = logfile.read_text(errors="replace")
        if "DUK_TOUCHDOWN_ECM " in log or "DUK_TOUCHDOWN_ERROR " in log:
            raise ValueError("advancing/error record before synchronized release")
        status = routes(node) if "DUK_TOUCHDOWN_SUBSCRIBED " in log else None
        if status and prior == status:
            break
        prior = status
        time.sleep(0.1)
    else:
        raise TimeoutError("no stable typed contact/pose routes at pause")
    n = END // dt
    reply = subprocess.check_output(
        [
            "gz",
            "service",
            "-s",
            "/world/touchdown/control",
            "--reqtype",
            "gz.msgs.WorldControl",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "5000",
            "--req",
            f"pause: true multi_step: {n}",
        ],
        text=True,
        timeout=8,
    )
    if not re.fullmatch(r"data:\s*true", reply.strip()):
        raise ValueError(f"world control rejected: {reply[:100]}")
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        # Server remains paused for subscriber callbacks to drain.
        log = logfile.read_text(errors="replace")
        rows = completed_rows(log)
        if (
            rows["ecm"]
            and rows["poses"]
            and rows["ecm"][-1]["ns"] == END
            and rows["poses"][-1]["ns"] == END
        ):
            break
        time.sleep(0.05)
    else:
        raise TimeoutError("missing last ECM/pose record at requested step")
    time.sleep(0.4)
    if routes(node) != status:
        raise ValueError("typed source/sink changed before drain")
    receipt.write_text(
        json.dumps({"before_step": status, "after_drain": status, "requested_steps": n})
    )


def stop(proc):
    if proc.poll() is not None:
        raise RuntimeError("Gazebo exited before cleanup")
    try:
        os.killpg(proc.pid, signal.SIGINT)
        code = proc.wait(timeout=5)
    except ProcessLookupError as exc:
        raise RuntimeError("Gazebo disappeared before cleanup") from exc
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=5)
        raise RuntimeError("Gazebo did not shut down cleanly")
    if code not in (0, -signal.SIGINT, 128 + signal.SIGINT):
        raise RuntimeError(f"Gazebo crashed during cleanup: status {code}")


def capture(work, build, dt, raw):
    logpath, receipt = work / "server.log", work / "routes.json"
    env = dict(os.environ)
    env["GZ_PARTITION"] = "duk_td_" + uuid.uuid4().hex
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.pathsep.join(
        filter(None, (str(build), env.get("GZ_SIM_SYSTEM_PLUGIN_PATH")))
    )
    with logpath.open("x") as log:
        server = subprocess.Popen(
            ["gz", "sim", "-v", "4", "-s", str(work / "world.sdf")],
            stdout=log,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        )
        try:
            p = subprocess.run(
                [
                    sys.executable,
                    str(HERE / "run_fixture.py"),
                    "--control",
                    str(logpath),
                    str(dt),
                    str(receipt),
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                env=env,
                timeout=50,
                text=True,
            )
            if p.returncode != 0:
                raise RuntimeError(
                    "paused-world orchestration failed: " + p.stdout[-1200:]
                )
            if server.poll() is not None:
                raise RuntimeError("server exited before requested cleanup")
        finally:
            try:
                stop(server)
            finally:
                raw["server_log"] = logpath.read_text(errors="replace")
                if receipt.exists():
                    raw["routes"] = parse(receipt.read_text())
    log = raw["server_log"]
    raw["loaded_engine_class"] = loaded_backend(log)
    return decode(log)


def loaded_backend(log):
    # Physics.cc emits this only after successful RequestEngine. Match the
    # library basename, not a parent directory containing the word "dartsim".
    # gz can toggle terminal colors between streamed fragments of the same
    # message. Strip only SGR for these checks; retain the original server log.
    log = re.sub(r"\x1b\[[0-9;]*m", "", log)
    matches = re.findall(r"Loaded \[([^\]\n]+)\] from library \[([^\]\n]+)\]", log)
    candidates = [
        name
        for name, path in matches
        if re.fullmatch(
            r"libgz-physics(?:7)?-dartsim-plugin\.so(?:\.\d+)*", Path(path).name
        )
    ]
    if len(candidates) != 1 or any(
        text in log
        for text in (
            "Contacts won't be computed",
            "[CollisionDetectorFeature]. Options will be ignored",
            "[SolverFeature]. Options will be ignored",
        )
    ):
        raise ValueError("missing/ambiguous loaded DART backend or unavailable feature")
    return candidates[0]


def verify_archive(out, rawout, accepted):
    """Check that the two CI files from this fresh attempt describe one run."""
    from touchdown_gate import score_case, score_suite

    report = parse(out.read_text())
    data = rawout.read_bytes()
    if (
        report["schema"] != "duk.public.touchdown.v1"
        or report["accepted"] is not accepted
        or report["raw_archive"]
        != {"filename": rawout.name, "bytes": len(data), "sha256": sha(data)}
    ):
        raise ValueError("artifact/status or compressed archive identity mismatch")
    archive = parse(gzip.decompress(data))
    cases = {name: (dt, w, off) for name, dt, w, off in TRIALS}
    summary = report["trials"]
    raw = archive["trials"]
    if (
        archive["schema"] != "duk.public.touchdown.raw.v1"
        or summary.keys() != raw.keys()
        or not summary.keys() <= cases.keys()
        or (accepted and summary.keys() != cases.keys())
    ):
        raise ValueError("invalid artifact case inventory")
    template = (HERE / "world.sdf").read_bytes()
    replay = []
    for name, row in summary.items():
        expected = world_bytes(template, *cases[name])
        evidence = raw[name]
        if evidence["world_sdf"].encode() != expected or row["world_sha256"] != sha(
            expected
        ):
            raise ValueError("reported and archived worlds differ")
        if row["accepted"] is True:
            if (
                not isinstance(evidence.get("server_log"), str)
                or not evidence["server_log"]
            ):
                raise ValueError("successful row without server log")
            if (
                evidence["routes"] != row["routes"]
                or loaded_backend(evidence["server_log"]) != row["loaded_engine_class"]
            ):
                raise ValueError("reported and archived route/backend differ")
            dt, width, off = cases[name]
            endpoints = {
                topic: {"type": cls, "publishers": 1, "subscribers": 1}
                for topic, cls in TOPICS.items()
            }
            expected_routes = {
                "before_step": endpoints,
                "after_drain": endpoints,
                "requested_steps": END // dt,
            }
            if evidence["routes"] != expected_routes:
                raise ValueError("incomplete archived discovery checks")
            score = score_case(
                **decode(evidence["server_log"]),
                dt_ns=dt,
                width_m=width,
                camber_deg=10,
                negative=off,
            )
            if score != row["score"]:
                raise ValueError("reported case does not reproduce from archive")
            replay.append(score)
        elif row["accepted"] is not False or accepted:
            raise ValueError("inconsistent case verdict")
    if accepted and (
        report["suite"]["accepted"] is not True
        or score_suite(replay) != report["suite"]
    ):
        raise ValueError("inconsistent suite verdict")


def run(out, rawout):
    from touchdown_gate import score_case, score_suite

    if out.resolve() == rawout.resolve() or any(
        os.path.lexists(f) or not f.parent.is_dir() for f in (out, rawout)
    ):
        raise ValueError(
            "two distinct fresh output files in existing directories required"
        )
    raw = {"schema": "duk.public.touchdown.raw.v1", "trials": {}}
    result = {
        "schema": "duk.public.touchdown.v1",
        "accepted": False,
        "scope": "Public synthetic native pair detection and transport. No continuous impact time, force, or physical robot measurement.",
        "source_sha256": {},
        "trials": {},
        "end_ns": END,
        "requested_backend": {
            "engine": "gz-physics-dartsim-plugin",
            "collision_detector": "ode",
            "solver": "dantzig",
        },
    }
    scores = []
    try:
        with tempfile.TemporaryDirectory(prefix="duk-touchdown-") as tmpname:
            tmp = Path(tmpname)
            build, src = tmp / "build", tmp / "src"
            src.mkdir()
            for n in SOURCE_NAMES:
                data = (HERE / n).read_bytes()
                (src / n).write_bytes(data)
                result["source_sha256"][n] = sha(data)
            subprocess.run(
                ["cmake", "-S", str(src), "-B", str(build)], check=True, timeout=90
            )
            subprocess.run(
                ["cmake", "--build", str(build), "-j2"], check=True, timeout=180
            )
            result["plugin_sha256"] = sha(
                (build / "libduk_touchdown_observer.so").read_bytes()
            )
            for name, dt, width, off in TRIALS:
                d = tmp / name
                d.mkdir()
                data = world_bytes((src / "world.sdf").read_bytes(), dt, width, off)
                (d / "world.sdf").write_bytes(data)
                rawcase = raw["trials"][name] = {"world_sdf": data.decode()}
                row = result["trials"][name] = {
                    "world_sha256": sha(data),
                    "accepted": False,
                }
                try:
                    streams = capture(d, build, dt, rawcase)
                    s = score_case(
                        **streams, dt_ns=dt, width_m=width, camber_deg=10, negative=off
                    )
                    if s.get("accepted") is not True:
                        raise ValueError("case score did not accept")
                    row.update(
                        score=s,
                        accepted=True,
                        routes=rawcase["routes"],
                        loaded_engine_class=rawcase["loaded_engine_class"],
                    )
                    scores.append(s)
                except (
                    OSError,
                    RuntimeError,
                    ValueError,
                    TypeError,
                    KeyError,
                    subprocess.SubprocessError,
                ) as exc:
                    row["error"] = str(exc)[:1600]
            if len(scores) == len(TRIALS):
                result["suite"] = score_suite(scores)
                if result["suite"].get("accepted") is not True:
                    raise ValueError("suite score did not accept")
                result["accepted"] = True
    except (
        OSError,
        RuntimeError,
        ValueError,
        TypeError,
        KeyError,
        subprocess.SubprocessError,
    ) as exc:
        result["error"] = str(exc)[:1600]
    compressed = gzip.compress(json.dumps(raw, allow_nan=False).encode(), mtime=0)
    with rawout.open("xb") as f:
        f.write(compressed)
    result["raw_archive"] = {
        "filename": rawout.name,
        "sha256": sha(compressed),
        "bytes": len(compressed),
    }
    with out.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")
    if result["accepted"] is not True:
        raise RuntimeError(f"touchdown qualification not accepted: {out}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--out", type=Path)
    group.add_argument("--verify-report", type=Path)
    parser.add_argument("--expected-verdict", choices=("pass", "reject"))
    group.add_argument("--control", nargs=3, help=argparse.SUPPRESS)
    parser.add_argument("--raw-out", type=Path)
    args = parser.parse_args()
    if args.verify_report:
        if args.raw_out is None or args.expected_verdict is None:
            parser.error("--verify-report needs --raw-out and --expected-verdict")
        verify_archive(
            args.verify_report, args.raw_out, args.expected_verdict == "pass"
        )
    elif args.control:
        log, dt, receipt = args.control
        control(Path(log), int(dt), Path(receipt))
    elif args.raw_out is None:
        parser.error("--raw-out required")
    else:
        run(args.out, args.raw_out)


if __name__ == "__main__":
    main()
