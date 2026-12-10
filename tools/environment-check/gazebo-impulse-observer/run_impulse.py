#!/usr/bin/env python3
"""Capture a public native wheel impulse matrix, or regrade its evidence offline."""

import argparse
import base64
import gzip
import importlib.util
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
TD = HERE.with_name("gazebo-touchdown-observer")
spec = importlib.util.spec_from_file_location(
    "duk_touchdown_harness", TD / "run_fixture.py"
)
td = importlib.util.module_from_spec(spec)
spec.loader.exec_module(td)
sys.path.insert(0, str(TD))  # touchdown_gate is also used by the immutable harness.
PINNED = {
    "CMakeLists.txt": "cfa2e7d8107dcf32c4dff0b1f7b3f28db034e06826bfaa709b42e4484f8d1e38",
    "TouchdownObserver.cc": "eae4a89fe5bb94eb7d62dcab57523920677d409219517cb394745e8e6f948762",
    "run_fixture.py": "22d397c4a0e1a6bdc0468dee7cc9e569abac6b445619c65612e6f19b5b097642",
    "touchdown_gate.py": "e743b74488f39b273f9abac36e709ea867d6dc0337d25f269e1693e6790d9a71",
    "world.sdf": "874cfb0b049b3badf3ede2109f1a7a361177ee6d50f2f8865fffc71ecdf117c3",
}
RAW, REPORT = "public-impulse-raw.json.gz", "public-impulse.json"
BASE_RAW, BASE_REPORT = "public-touchdown-raw.json.gz", "public-touchdown.json"
EXTRA = b'<plugin filename="libduk_impulse_observer.so" name="duk::ImpulseObserver" />'
TAG = (
    b'<plugin filename="libduk_touchdown_observer.so" name="duk::TouchdownObserver" />'
)
LIBS = ("libduk_touchdown_observer.so", "libduk_impulse_observer.so")
CLASS = "gz::physics::dartsim::Plugin"
VENDORS = {
    "physics": ("gz_physics_vendor", "gz-physics7-config-version.cmake", "7.9.0"),
    "dart": ("gz_dartsim_vendor", "dartconfigversion.cmake", "6.13.2"),
}
PREFIX = Path("/opt/ros/jazzy/opt")
CASES = {n: (dt, w, off) for n, dt, w, off in td.TRIALS}
ERRORS = (
    KeyError,
    ValueError,
    OSError,
    RuntimeError,
    TypeError,
    subprocess.SubprocessError,
)


def need(ok, message):
    if not ok:
        raise ValueError(message)


def sources():
    hashes = {n: td.sha((TD / n).read_bytes()) for n in PINNED}
    need(hashes == PINNED, "original touchdown source hash mismatch")
    return {
        TD.name: hashes,
        HERE.name: {
            n: td.sha((HERE / n).read_bytes())
            for n in (
                "CMakeLists.txt",
                "ImpulseObserver.cc",
                "impulse_gate.py",
                "run_impulse.py",
            )
        },
    }


def world(dt, width, off):
    base = td.world_bytes((TD / "world.sdf").read_bytes(), dt, width, off)
    need(base.count(TAG) == 1 and EXTRA not in base, "unexpected original world")
    return base.replace(TAG, TAG + b"\n    " + EXTRA)


def impulse_rows(log):
    rows = []
    for line in log.splitlines():
        if line.startswith("DUK_IMPULSE_"):
            tag, _, payload = line.partition(" ")
            need(
                tag == "DUK_IMPULSE_ECM",
                f"unrecognized/error impulse marker: {line[:400]}",
            )
            rows.append(td.parse(payload))
    need(rows, "no native impulse rows")
    return rows


def engine_path(log):
    need(td.loaded_backend(log) == CLASS, "unexpected loaded class")
    clean = re.sub(r"\x1b\[[0-9;]*m", "", log)
    paths = re.findall(
        r"Loaded \[" + re.escape(CLASS) + r"\] from library \[([^\]\n]+)\]", clean
    )
    need(len(paths) == 1, "ambiguous DART library path")
    p = Path(paths[0])
    need(
        p.parent == PREFIX / "gz_physics_vendor/lib/gz-physics-7/engine-plugins"
        and re.fullmatch(r"libgz-physics(?:7)?-dartsim-plugin\.so(?:\.\d+)*", p.name),
        "unexpected DART plugin load path",
    )
    return str(p)


def dart_path(ldd):
    need("not found" not in ldd, "unresolved ldd dependency")
    lines = re.findall(
        r"^\s*(libdart\.so(?:\.\d+)*)\s+=>\s+(/\S+)\s+\(0x[\da-fA-F]+\)\s*$", ldd, re.M
    )
    need(len(lines) == 1, "missing/ambiguous linked DART core in ldd")
    soname, value = lines[0]
    p = Path(value)
    need(
        p.parent == PREFIX / "gz_dartsim_vendor/lib" and p.name == soname,
        "unregistered linked DART",
    )
    return value


def stdout(*cmd):
    return subprocess.check_output(
        cmd, text=True, timeout=30, env={**os.environ, "LC_ALL": "C"}
    )


def walk_links(start, vendor, targets=None):
    """Collect or replay the on-disk symlink chain, without executing a binary."""
    p = Path(start)
    seen, links = set(), []
    while True:
        need(
            p.is_relative_to(PREFIX / vendor) and p not in seen and len(seen) < 32,
            "invalid vendor symlink chain",
        )
        seen.add(p)
        if targets is None:
            if not p.is_symlink():
                break
            target = os.readlink(p)
        else:
            if len(links) == len(targets):
                break
            target = targets[len(links)]
        need(isinstance(target, str) and target != "", "invalid symlink target")
        links.append(target)
        p = Path(os.path.normpath(p.parent / target))
    return p, links


def document_dependency(evidence, plugin):
    """Record actual loader trace, ELF identity, package ownership and version files."""
    evidence["plugin"] = plugin
    evidence["ldd"] = stdout("ldd", plugin)
    core = dart_path(evidence["ldd"])
    for key, path in (("physics", plugin), ("dart", core)):
        vendor, name, _ = VENDORS[key]
        package = "ros-jazzy-" + vendor.replace("_", "-")
        files = stdout("dpkg-query", "-L", package).splitlines()
        versions = [Path(s) for s in files if Path(s).name.lower() == name]
        need(
            len(versions) == 1, f"missing/ambiguous installed version file for {vendor}"
        )
        versionfile = versions[0]
        real, links = walk_links(path, vendor)
        need(
            real == Path(path).resolve(strict=True),
            "unrecorded vendor path indirection",
        )
        evidence[key] = {
            "resolved": str(real),
            "symlink_targets": links,
            "file_sha256": td.sha(real.read_bytes()),
            "owner": stdout("dpkg-query", "-S", str(real)).strip(),
            "debian_version": stdout("dpkg-query", "-W", "-f=${Version}", package),
            "cmake_path": str(versionfile),
            "cmake_contents": versionfile.read_text(),
            "cmake_owner": stdout("dpkg-query", "-S", str(versionfile)).strip(),
        }


def check_provenance(e, plugin):
    need(e["plugin"] == plugin, "loaded/inspected engine paths differ")
    core = dart_path(e["ldd"])
    result = {"class": CLASS, "loaded_plugin": plugin, "linked_dart": core}
    for k in ("physics", "dart"):
        vendor, config, expected = VENDORS[k]
        pkg = "ros-jazzy-" + vendor.replace("_", "-")
        row = e[k]
        file, cmake = Path(row["resolved"]), Path(row["cmake_path"])
        need(
            all(
                p.is_relative_to(PREFIX / vendor) and ".." not in p.parts
                for p in (file, cmake)
            )
            and cmake.name.lower() == config
            and re.fullmatch(r"[0-9a-f]{64}", row["file_sha256"]),
            f"bad {k} file identity",
        )
        start = plugin if k == "physics" else core
        targets = row["symlink_targets"]
        need(
            isinstance(targets, list) and walk_links(start, vendor, targets)[0] == file,
            f"unverified {k} realpath",
        )
        basename = (
            r"libgz-physics(?:7)?-dartsim-plugin" if k == "physics" else r"libdart"
        )
        need(
            re.fullmatch(basename + r"\.so(?:\.\d+)*", file.name),
            f"unexpected {k} library name",
        )
        for f, owner in ((file, row["owner"]), (cmake, row["cmake_owner"])):
            need(
                re.fullmatch(
                    re.escape(pkg) + r"(?::[a-z0-9-]+)?: " + re.escape(str(f)), owner
                ),
                f"{k} owner mismatch",
            )
        versions = re.findall(
            r'^\s*set\(PACKAGE_VERSION\s+"?(\d+\.\d+\.\d+)"?\s*\)',
            row["cmake_contents"],
            re.M | re.I,
        )
        need(
            versions == [expected],
            f"unexpected {k} CMake version: {versions!r}, expected {expected}",
        )
        need(
            re.fullmatch(r"[A-Za-z0-9.+:~\-]+", row["debian_version"]),
            "invalid Debian version",
        )
        for library in (Path(start), file):
            suffix = library.name.partition(".so.")[2]
            need(
                not suffix or expected == suffix or expected.startswith(suffix + "."),
                f"{k} library/config version conflict",
            )

        result[k] = {
            "resolved": str(file),
            "sha256": row["file_sha256"],
            "debian_package": pkg,
            "debian_version": row["debian_version"],
            "cmake_version": versions[0],
            "cmake_file": str(cmake),
            "cmake_sha256": td.sha(row["cmake_contents"].encode()),
        }
    return result


def reference(raw):
    # Bundle the *separately captured* uninstrumented control for standalone replay.
    with tempfile.TemporaryDirectory() as tmp:
        out, gz = Path(tmp) / BASE_REPORT, Path(tmp) / BASE_RAW
        out.write_text(raw["control"]["report"])
        gz.write_bytes(
            base64.b64decode(raw["control"]["compressed_b64"], validate=True)
        )
        td.verify_archive(out, gz, True)
        report = td.parse(out.read_text())
        need(report["source_sha256"] == PINNED, "control source mismatch")
        return report


def event_signature(s):
    return {k: s[k] for k in ("accepted", "first_pair_bracket_ns", "first_stock_ns")}


def routes(dt):
    ep = {
        t: {"type": c, "publishers": 1, "subscribers": 1} for t, c in td.TOPICS.items()
    }
    return {"before_step": ep, "after_drain": ep, "requested_steps": td.END // dt}


def evaluate(raw):
    """Deterministic processing for both initial decision and archived replay."""
    from impulse_gate import score_impulse_suite
    from touchdown_gate import score_case, score_suite

    result = {
        "schema": "duk.public.impulse.v1",
        "accepted": False,
        "run_key": raw["run_key"],
        "revision": raw["revision"],
        "source_sha256": raw["source_sha256"],
        "trials": {},
        "scope": "Discrete world-z impulse of one synthetic falling cylinder, not R42, hardware or continuous force.",
    }
    try:
        if "setup_error" in raw:
            raise ValueError(raw["setup_error"])
        baseline = reference(raw)
        result["control_archive"] = baseline["raw_archive"]
        builds = raw["plugin_sha256"]
        need(
            set(builds) == set(LIBS)
            and all(re.fullmatch(r"[0-9a-f]{64}", v) for v in builds.values()),
            "incomplete observer binaries",
        )
        result["plugin_sha256"] = builds
        need(raw["trials"].keys() == CASES.keys(), "incomplete/replaced world matrix")
        streams, events, paths = {}, [], set()
        for name, (dt, width, off) in CASES.items():
            trial = result["trials"][name] = {"event_accepted": False}
            try:
                rec = raw["trials"][name]
                data = world(dt, width, off)
                need(rec["world_sdf"].encode() == data, "archived world mismatch")
                trial["world_sha256"] = td.sha(data)
                if "capture_error" in rec:
                    raise ValueError(rec["capture_error"])
                log = rec["server_log"]
                paths.add(engine_path(log))
                need(rec["routes"] == routes(dt), "invalid type/discovery receipt")
                rows = td.decode(log)
                s = score_case(
                    **rows, dt_ns=dt, width_m=width, camber_deg=10, negative=off
                )
                sig = event_signature(s)
                need(
                    sig["accepted"] is True
                    and sig == event_signature(baseline["trials"][name]["score"]),
                    "native event differs from uninstrumented control",
                )
                trial.update(event_accepted=True, original_event=sig)
                events.append(s)
                streams[name] = {**rows, "impulse": impulse_rows(log)}
            except ERRORS as e:
                trial["error"] = str(e)
        if len(events) == len(CASES):
            result["original_event_suite"] = score_suite(events)
        need(
            len(streams) == len(CASES) and len(paths) == 1,
            "native case(s) missing or rejected; see trials",
        )
        if "dependency_error" in raw:
            raise ValueError(raw["dependency_error"])
        result["runtime"] = check_provenance(raw["dependency"], paths.pop())
        result["impulse"] = score_impulse_suite(streams)
        need(
            result["original_event_suite"]["accepted"] is True
            and result["impulse"]["accepted"] is True,
            "native suite rejected",
        )
        result["accepted"] = True
    except ERRORS as e:
        result["error"] = str(e)
    return result


def command(raw, *args):
    p = subprocess.run(
        args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=180
    )
    raw["build_log"].append(
        {"command": list(args), "status": p.returncode, "output": p.stdout}
    )
    p.check_returncode()


def collect(raw, control, tmp):
    td.verify_archive(control / BASE_REPORT, control / BASE_RAW, True)
    raw["control"] = {
        "report": (control / BASE_REPORT).read_text(),
        "compressed_b64": base64.b64encode((control / BASE_RAW).read_bytes()).decode(),
    }
    lib = tmp / "lib"
    lib.mkdir()
    for n, source in enumerate((TD, HERE)):
        build = tmp / f"build{n}"
        command(
            raw,
            "cmake",
            "-S",
            str(source),
            "-B",
            str(build),
            f"-DCMAKE_LIBRARY_OUTPUT_DIRECTORY={lib}",
        )
        command(raw, "cmake", "--build", str(build), "-j2")
    raw["plugin_sha256"] = {n: td.sha((lib / n).read_bytes()) for n in LIBS}
    for name, (dt, width, off) in CASES.items():
        d = tmp / name
        d.mkdir()
        data = world(dt, width, off)
        (d / "world.sdf").write_bytes(data)
        rec = raw["trials"][name] = {"world_sdf": data.decode()}
        try:
            td.capture(d, lib, dt, rec)
        except ERRORS as e:
            rec["capture_error"] = str(e)
    try:
        paths = {
            engine_path(rec["server_log"])
            for rec in raw["trials"].values()
            if "capture_error" not in rec
        }
        need(len(paths) == 1, "no unique successful engine load path")
        document_dependency(raw["dependency"], paths.pop())
    except ERRORS as e:
        raw["dependency_error"] = str(e)


def identity(key, rev):
    need(
        re.fullmatch(r"[1-9]\d*-[1-9]\d*", key) and re.fullmatch(r"[0-9a-f]{40}", rev),
        "invalid run ID-attempt or checkout SHA",
    )


def json_bytes(value):
    return json.dumps(
        value, allow_nan=False, sort_keys=True, separators=(",", ":")
    ).encode()


def digest(data):
    return {"filename": RAW, "sha256": td.sha(data), "bytes": len(data)}


def run(outdir, control, key, rev):
    identity(key, rev)
    need(
        outdir.name == f"public-impulse-{key}"
        and control == outdir.with_name(f"public-touchdown-{key}"),
        "require sibling dirs for the same CI attempt",
    )
    outdir.mkdir()  # fail before writing on collision, including stale previous reports
    raw = {
        "schema": "duk.public.impulse.raw.v1",
        "run_key": key,
        "revision": rev,
        "source_sha256": sources(),
        "build_log": [],
        "trials": {},
        "dependency": {},
    }
    try:
        with tempfile.TemporaryDirectory(dir=outdir, prefix="work-") as tmp:
            collect(raw, control, Path(tmp).resolve())
    except ERRORS as e:
        raw["setup_error"] = str(e)
    result = evaluate(raw)
    data = gzip.compress(json_bytes(raw), mtime=0)
    result["raw_archive"] = digest(data)
    (outdir / RAW).write_bytes(data)
    (outdir / REPORT).write_text(json.dumps(result, allow_nan=False, indent=2) + "\n")
    need(result["accepted"], "impulse suite did not pass: " + str(outdir / REPORT))


def verify(outdir, key, rev, accepted):
    identity(key, rev)
    data = (outdir / RAW).read_bytes()
    report = td.parse((outdir / REPORT).read_text())
    need(report["raw_archive"] == digest(data), "compressed raw archive mismatch")
    raw = td.parse(gzip.decompress(data))
    need(
        raw["schema"] == "duk.public.impulse.raw.v1"
        and raw["run_key"] == key
        and raw["revision"] == rev
        and raw["source_sha256"] == sources(),
        "run/revision/source mismatch",
    )
    replay = evaluate(raw)
    replay["raw_archive"] = digest(data)
    need(
        replay["accepted"] is accepted and json_bytes(report) == json_bytes(replay),
        "replay or expected verdict mismatch",
    )
    return report


def brief(value):
    # Per-step ledgers remain in the downloadable JSON, not the job summary.
    if isinstance(value, dict):
        return {k: brief(v) for k, v in value.items() if k != "ledger"}
    if isinstance(value, list):
        return [brief(v) for v in value]
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--run", type=Path)
    group.add_argument("--verify", type=Path)
    parser.add_argument("--control-dir", type=Path)
    parser.add_argument("--run-key", required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--expected", choices=["pass", "reject"])
    a = parser.parse_args()
    if a.run:
        if a.control_dir is None or a.expected is not None:
            parser.error("capture requires --control-dir and no --expected")
        run(a.run, a.control_dir, a.run_key, a.revision)
    else:
        if a.expected is None or a.control_dir is not None:
            parser.error("replay requires --expected and no --control-dir")
        print(
            json.dumps(
                brief(verify(a.verify, a.run_key, a.revision, a.expected == "pass")),
                indent=2,
            )
        )


if __name__ == "__main__":
    main()
