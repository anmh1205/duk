#!/usr/bin/env python3
"""Same-run native centroidal momentum and point velocities on a public four-bar."""

import hashlib
import importlib.util
import json
import math
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location(
    "floating", HERE.parent / "smoke-public-gazebo-floating-loop.py"
)
floating = importlib.util.module_from_spec(spec)
spec.loader.exec_module(floating)
loop = floating.loop
# Absolute a priori limits for this 15.1 kg, 0.39 s dynamic observation.
MAX_P = 0.005  # N s; equivalent to 0.33 mm/s COM velocity drift
MAX_H = 0.002  # N m s; < 1% of commanded 0.3 N m s joint impulse
MIN_RELATIVE_W = 0.01  # rad/s; independently reject a frozen angular velocity channel
POSE_MATCH = 1e-8  # Same logical pose, two independent representations (m, rad).
MAX_BYTES = 1024 * 1024
PROBE = (0.2, 0.0, 0.1)  # virtual link-local point [m], unrelated to a real robot
POINT_MAX = 0.012  # m/s; 1 ms physics step under g gives 4.905 mm/s half-step bias
ROTATING_MAX = 0.006  # m/s; rotational contribution, excluding common free fall
STENCIL_MAX = 0.002  # m/s; difference between the two centered estimates
MIN_POINT_EFFECT = 0.05  # m/s; require genuinely distinguishable probe vs origin


def world_bytes():
    root = ET.fromstring(floating.world_bytes())
    ET.SubElement(
        root.find("world"),
        "plugin",
        filename="libduk_momentum_observer.so",
        name="duk::MomentumObserver",
    )
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def declared():
    # Audit native values against pinned public source. Do NOT substitute XML
    # masses, COMs or inertias for missing native measurements.
    inertials = {}
    for link in ET.fromstring(floating.world_bytes()).findall("./world/model/link"):
        body = link.find("inertial")
        pos = [float(v) for v in body.findtext("pose", "0 0 0 0 0 0").split()]
        J = np.array(
            [
                [
                    float(body.findtext("inertia/i" + "".join(sorted(a + b))))
                    for b in "xyz"
                ]
                for a in "xyz"
            ]
        )
        inertials[link.get("name")] = (
            float(body.findtext("mass")),
            np.array(pos[:3]),
            Rotation.from_euler("xyz", pos[3:]),
            J,
        )
    if set(inertials) != loop.NAMES:
        raise ValueError("pinned fixture roster mismatch")
    return inertials


def _array(x, shape):
    a = np.asarray(x, dtype=object)
    if a.shape != shape or any(type(v) not in (float, int) for v in a.flat):
        raise ValueError("malformed native numeric state")
    a = a.astype(float)
    if not np.isfinite(a).all():
        raise ValueError("nonfinite native numeric state")
    return a


def _same(measured, expected, label):
    if not np.allclose(measured, expected, rtol=0, atol=1e-10):
        raise ValueError(label)


def exact_keys(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("duplicate native field")
    return obj


def centroidal(m, r, v, w, J):
    """All vectors expressed in world axes; each J is central in world axes."""
    linear = m[:, None] * v
    M, P = m.sum(), linear.sum(axis=0)
    center = np.einsum("i,ij->j", m, r) / M
    orbit = np.cross(r - center, m[:, None] * (v - P / M))
    spin = np.einsum("ijk,ik->ij", J, w)
    return P, (orbit + spin).sum(axis=0)


class ThresholdFailure(ValueError):
    """An intact numeric observation failed a preregistered physical threshold."""

    def __init__(self, message, report):
        super().__init__(message)
        self.report = report


def pose_witness(samples):
    """Temporary independent transport report from the same paused-step run."""
    return [
        {
            "ns": ns,
            "links": {
                name: [p.tolist(), q.as_quat().tolist()]
                for name, (p, q) in bodies.items()
            },
        }
        for ns, bodies in sorted(samples.items())
    ]


class Excitation(floating.Excitation):
    def measure(self, step, pubs, samples, transitions):
        report = super().measure(step, pubs, samples, transitions)
        report["_pose_witness"] = pose_witness(samples)
        return report


def observe(deadline):
    return loop.observe(
        deadline, world_frame=True, end_ns=floating.END, excitation=Excitation()
    )


def point_velocity_gate(rows, witness):
    """Exact-grid native velocities vs a *separate* Pose_V position history.

    Caller must also pass the original same-run identity, pose and native
    momentum gate. These two interfaces share a simulation, not an estimator.
    """
    grid = list(range(loop.TICK, floating.END + 1, loop.TICK))
    names = sorted(loop.NAMES)
    if len(rows) != len(grid) or len(witness) != len(grid):
        raise ValueError("incomplete point velocity grid")
    origin, arm, native_point, native_origin = [], [], [], []
    for ns, row, pose in zip(grid, rows, witness, strict=True):
        if (
            type(row["ns"]) is not int
            or row["ns"] != ns
            or type(pose["ns"]) is not int
            or pose["ns"] != ns
            or set(row["links"]) != set(names)
            or set(pose["links"]) != set(names)
            or not np.array_equal(_array(row["probe_local_m"], (3,)), PROBE)
        ):
            raise ValueError("point velocity stamps, point or roster do not match")
        o, r, vp, v0 = [], [], [], []
        for n in names:
            pos, quat = pose["links"][n]
            q = _array(quat, (4,))
            _same(np.linalg.norm(q), 1.0, "invalid point pose orientation")
            o.append(_array(pos, (3,)))
            r.append(Rotation.from_quat(q).apply(PROBE))
            vp.append(_array(row["links"][n]["vp"], (3,)))
            v0.append(_array(row["links"][n]["v0"], (3,)))
        origin.append(o)
        arm.append(r)
        native_point.append(vp)
        native_origin.append(v0)
    origin, arm, vp, v0 = map(np.asarray, (origin, arm, native_point, native_origin))
    keep = np.array(
        [
            i
            for i in range(2, len(grid) - 2)
            if grid[i + 2] <= floating.REST_END or grid[i - 2] > floating.REST_END
        ]
    )
    h = loop.TICK * 1e-9

    def derivatives(x):
        fine = (x[keep + 1] - x[keep - 1]) / (2 * h)
        coarse = (x[keep + 2] - x[keep - 2]) / (4 * h)
        return (4 * fine - coarse) / 3, np.linalg.norm(fine - coarse, axis=-1)

    velocity, stencil = derivatives(origin + arm)
    rotation_velocity, rotation_stencil = derivatives(arm)
    full_err = np.linalg.norm(velocity - vp[keep], axis=-1)
    rotation_err = np.linalg.norm(rotation_velocity - (vp - v0)[keep], axis=-1)
    frame_effect = np.linalg.norm((vp - v0)[keep], axis=-1)
    if not all(
        np.isfinite(x).all()
        for x in (full_err, rotation_err, stencil, rotation_stencil, frame_effect)
    ):
        raise ValueError("nonfinite point velocity result")
    fi, fj = np.unravel_index(np.argmax(full_err), full_err.shape)
    # Two late *same-link* observations; a single anomalous vector cannot
    # establish a physically distinguishable test point.
    separation = float(frame_effect[-2:].min(axis=0).max())
    max_stencil = float(max(stencil.max(), rotation_stencil.max()))
    accepted = bool(
        full_err.max() <= POINT_MAX
        and rotation_err.max() <= ROTATING_MAX
        and max_stencil <= STENCIL_MAX
        and separation >= MIN_POINT_EFFECT
    )
    return {
        "accepted": accepted,
        "source": "native Link::WorldLinearVelocity(ECM, fixed link-local point) vs derivative of independently observed world Pose_V origin plus rotated point",
        "scope": "same simulator; virtual point on seven public links, not wheel/ground, hardware, physical truth, ROS tracking or a derivative accuracy guarantee",
        "comparison_frame": "world XYZ",
        "probe_local_m": list(PROBE),
        "source_period_ns": loop.TICK,
        "centered_stencil_halfwidth_ms": [10, 20],
        "estimator": "(4*D10-D20)/3; no time shift, interpolation, fitted bias or crossing 100 ms command boundary",
        "scored_center_ns": [grid[i] for i in keep],
        "scored_links": names,
        "point_velocity_pairs": int(full_err.size),
        "max_point_speed_vector_error_m_s": float(full_err.max()),
        "rms_point_speed_vector_error_m_s": float(np.sqrt(np.mean(full_err**2))),
        "max_error_stamp_ns": grid[keep[fi]],
        "max_error_link": names[fj],
        "max_rotating_contribution_error_m_s": float(rotation_err.max()),
        "max_stencil_difference_m_s": max_stencil,
        "supported_same_link_rotating_effect_m_s": separation,
        "maxima_point_rotation_stencil_m_s": [POINT_MAX, ROTATING_MAX, STENCIL_MAX],
        "minimum_supported_rotating_effect_m_s": MIN_POINT_EFFECT,
    }


def measure(data, gz_version, pose_report, *, check_point_velocity=False):
    # A same-run gate: no interpolation, no separate reference run masquerading
    # as a timestamp match, no partial intervals. Link/physics identities are
    # stable, measured at one PostUpdate for each row.
    if (
        pose_report["samples"] != 40
        or pose_report["first_ns"] != loop.TICK
        or pose_report["last_ns"] != floating.END
        or pose_report["sample_period_ns"] != loop.TICK
        or pose_report["commanded_and_observed_states"] != ["detached", "attached"]
        or pose_report["command_nm"] != floating.TORQUE
    ):
        raise ValueError("matching floating pose/actuation gate required")
    if not isinstance(data, bytes) or not 0 < len(data) <= MAX_BYTES:
        raise ValueError("invalid native telemetry size")
    rows = [
        json.loads(line, object_pairs_hook=exact_keys) for line in data.splitlines()
    ]
    grid = range(loop.TICK, floating.END + 1, loop.TICK)
    if len(rows) != len(grid):
        raise ValueError("incomplete native lattice")
    contract = declared()
    witness = pose_report.get("_pose_witness")
    if not isinstance(witness, list) or len(witness) != len(grid):
        raise ValueError("incomplete transport pose witness")
    ids, history, pose_errors = None, [], []
    for ns, row, pose in zip(grid, rows, witness, strict=True):
        if (
            type(pose["ns"]) is not int
            or pose["ns"] != ns
            or not isinstance(pose["links"], dict)
            or set(pose["links"]) != loop.NAMES
        ):
            raise ValueError("transport pose grid/roster mismatch")
        if (
            row["gz_sim_build"] != gz_version
            or type(row["ns"]) is not int
            or row["ns"] != ns
            or type(row["dt"]) is not int
            or row["dt"] != 1_000_000
            or type(row["iteration"]) is not int
            or row["iteration"] != ns // 1_000_000
        ):
            raise ValueError("mixed build or incorrect native source time")
        g = _array(row["gravity"], (3,))
        _same(g, [0, 0, -9.81], "wrong measured gravity")
        links = row["links"]
        if set(links) != loop.NAMES:
            raise ValueError("invalid native link roster")
        now_ids = {name: x["id"] for name, x in links.items()}
        if (
            any(type(i) is not int or i < 1 for i in now_ids.values())
            or len(set(now_ids.values())) != len(links)
            or (ids is not None and ids != now_ids)
        ):
            raise ValueError("duplicate or changed link entity")
        ids = now_ids
        m, r, v, w, J = [], [], [], [], []
        omegas = {}
        for name in sorted(links):
            x = links[name]
            mass, offset, relative, declared_J = contract[name]
            native_m = x["mass"]
            if type(native_m) not in (int, float) or native_m != mass:
                raise ValueError("wrong native mass")
            at, origin, vc, vo, omega = (
                _array(x[key], (3,)) for key in ("r", "r0", "v", "v0", "w")
            )
            quat = _array(x["q_wxyz"], (4,))
            _same(np.linalg.norm(quat), 1.0, "invalid inertial frame orientation")
            rotation = Rotation.from_quat(quat[[1, 2, 3, 0]])
            mat = rotation.as_matrix()
            link_rotation = rotation * relative.inv()
            pose_origin, pose_q = pose["links"][name]
            pose_origin = _array(pose_origin, (3,))
            pose_q = _array(pose_q, (4,))
            _same(np.linalg.norm(pose_q), 1.0, "invalid transport link orientation")
            dp = float(np.linalg.norm(origin - pose_origin))
            dtheta = float(
                (link_rotation.inv() * Rotation.from_quat(pose_q)).magnitude()
            )
            if not (dp <= POSE_MATCH and dtheta <= POSE_MATCH):
                raise ValueError(
                    f"ECM/transport pose mismatch at {ns} on {name}: {dp} m, {dtheta} rad"
                )
            pose_errors.append((dp, dtheta))
            _same(
                at - origin,
                link_rotation.apply(offset),
                "wrong COM offset",
            )
            _same(vc - vo, np.cross(omega, at - origin), "velocity not at link COM")
            tensor = _array(x["I_world"], (3, 3))
            _same(tensor, mat @ declared_J @ mat.T, "wrong world-frame central inertia")
            m.append(native_m)
            r.append(at)
            v.append(vc)
            w.append(omega)
            J.append(tensor)
            omegas[name] = omega
        P, H = centroidal(*map(np.array, (m, r, v, w, J)))
        speed = min(
            np.linalg.norm(omegas[a] - omegas[b])
            for a, b in [("link_1", "link_2"), ("link_3", "link_4")]
        )
        if not np.isfinite([*P, *H, speed]).all():
            raise ValueError("nonfinite native momentum result")
        history.append((P, H, speed))
    P, H, speeds = (np.array(a) for a in zip(*history, strict=True))
    elapsed = (np.array(grid) - grid[0]) * 1e-9
    p_err = np.linalg.norm(P - P[0] - sum(m) * elapsed[:, None] * g, axis=1)
    h_err = np.linalg.norm(H - H[0], axis=1)
    peak_p, peak_h = float(p_err.max()), float(h_err.max())
    last_rate = float(np.min(speeds[-2:]))
    accepted = last_rate >= MIN_RELATIVE_W and peak_p <= MAX_P and peak_h <= MAX_H
    report = {
        "accepted": accepted,
        "momentum_accepted": bool(accepted),
        "point_velocity_status": "not_evaluated"
        if check_point_velocity
        else "not_requested",
        "source": "native Gazebo PostUpdate ECM; WorldInertialPose, WorldInertiaMatrix, WorldLinearVelocity(local COM), WorldAngularVelocity",
        "limits": "same-run public bench only, native ECM values not independent DART solver readback; reference is measured first sample, not launch t=0",
        "first_ns": grid[0],
        "last_ns": grid[-1],
        "sample_period_ns": loop.TICK,
        "samples": len(rows),
        "source_dt_ns": rows[0]["dt"],
        "stable_physical_link_count_including_dummy": len(ids),
        "total_native_mass_kg": sum(m),
        "native_world_gravity_m_s2": g.tolist(),
        "first_P_kg_m_s": P[0].tolist(),
        "last_P_kg_m_s": P[-1].tolist(),
        "first_H_about_COM_kg_m2_s": H[0].tolist(),
        "last_H_about_COM_kg_m2_s": H[-1].tolist(),
        "max_linear_impulse_residual_N_s": peak_p,
        "max_centroidal_angular_impulse_residual_N_m_s": peak_h,
        "linear_residual_peak_ns": grid[int(np.argmax(p_err))],
        "angular_residual_peak_ns": grid[int(np.argmax(h_err))],
        "min_either_hinge_relative_speed_last_two_rad_s": last_rate,
        "limits_N_s_N_m_s_rad_s": [MAX_P, MAX_H, MIN_RELATIVE_W],
        "transport_ECM_pose_pairs": len(pose_errors),
        "max_transport_ECM_position_difference_m": max(p for p, _ in pose_errors),
        "max_transport_ECM_orientation_difference_rad": max(a for _, a in pose_errors),
        "transport_ECM_pose_limits_m_rad": [POSE_MATCH, POSE_MATCH],
        "native_jsonl_sha256": hashlib.sha256(data).hexdigest(),
    }
    if not accepted:
        raise ThresholdFailure(
            f"momentum gate: max |ΔP-MgΔt|={peak_p} (limit {MAX_P} N s); "
            f"max |ΔH_COM|={peak_h} (limit {MAX_H} N m s); final pair rate "
            f"{last_rate} rad/s (min {MIN_RELATIVE_W})",
            report,
        )
    if check_point_velocity:
        point = point_velocity_gate(rows, witness)
        # Bind the independent geometry input, not only the C++ JSONL. This
        # digest identifies the canonical collected content, not a publisher.
        point["transport_pose_witness_sha256"] = hashlib.sha256(
            json.dumps(
                witness, sort_keys=True, separators=(",", ":"), allow_nan=False
            ).encode("ascii")
        ).hexdigest()
        report["native_point_velocity"] = point
        report["point_velocity_status"] = "passed" if point["accepted"] else "failed"
        if not point["accepted"]:
            report["accepted"] = False
            raise ThresholdFailure("native point velocity gate failed", report)
    return report


def run(out, timeout=100):
    if not out.parent.is_dir() or os.path.lexists(out):
        raise ValueError("--out must be new, in an existing directory")
    if not math.isfinite(timeout) or not 0 < timeout <= 300:
        raise ValueError("timeout must be finite in (0, 300]")
    with tempfile.TemporaryDirectory(prefix="duk_momentum_build_") as d:
        tmp = Path(d)
        src, build = tmp / "src", tmp / "build"
        src.mkdir()
        hashes = {}
        for name in ("MomentumObserver.cc", "CMakeLists.txt"):
            blob = (HERE / name).read_bytes()
            (src / name).write_bytes(blob)
            hashes[name] = hashlib.sha256(blob).hexdigest()
        subprocess.run(
            ["cmake", "-S", str(src), "-B", str(build)], timeout=90, check=True
        )
        subprocess.run(["cmake", "--build", str(build), "-j2"], timeout=180, check=True)
        hashes["plugin_binary"] = hashlib.sha256(
            (build / "libduk_momentum_observer.so").read_bytes()
        ).hexdigest()

        threshold_failure = None

        def inspect(directory, version, poses):
            nonlocal threshold_failure
            path = directory / "native-momentum.jsonl"
            if (
                not path.is_file()
                or path.is_symlink()
                or path.stat().st_size > MAX_BYTES
            ):
                raise ValueError("no complete bounded native telemetry file")
            try:
                observation = measure(
                    path.read_bytes(),
                    version["gazebo_sim"],
                    poses,
                    check_point_velocity=True,
                )
            except ThresholdFailure as err:
                # Preserve numeric failure evidence, but still exit nonzero below.
                observation = err.report
                threshold_failure = err
            # Only aggregates leave the isolated local run directory.
            del poses["_pose_witness"]
            return observation | {"sha256": hashes}

        loop.run(
            out,
            timeout,
            build=world_bytes,
            observer_script=__file__,
            schema="duk.public.gazebo-floating-four-bar-momentum.v2",
            scope=floating.SCOPE,
            plugin_directory=build,
            inspect_native=inspect,
        )
        if threshold_failure is not None:
            raise threshold_failure


if __name__ == "__main__":
    loop.main(
        run_fn=run,
        observe_fn=observe,
        description=__doc__,
        success="Saved public native momentum and point-velocity report:",
    )
