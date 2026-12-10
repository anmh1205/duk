#!/usr/bin/env python3
"""Public free-fall four-bar, no ground/contact, on a native paused Gazebo server.

Only an instrument bench: seven inertias include the upstream 0.1 kg dummy.
No DUK CAD, wheel, contact, ROS controller or hardware equivalence is tested.
"""

import importlib.util
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

spec = importlib.util.spec_from_file_location(
    "anchored_loop", Path(__file__).with_name("smoke-public-gazebo-loop.py")
)
loop = importlib.util.module_from_spec(spec)
spec.loader.exec_module(loop)

TICK = loop.TICK
REST_END, END = 10 * TICK, 40 * TICK
RESPONSE_END = 20 * TICK
RESPONSE_MIN = 0.002  # rad, supported response by 100 ms after publication
TORQUE = 1.0  # N m on the internal Y hinge, commanded for 300 ms
DRIFT_MAX, SWEEP_MIN, OFF_AXIS_MAX = 0.002, 0.02, 0.005  # rad
DROP_MIN, BALLISTIC_MAX = 0.20, 0.005  # m
JOINT = "joint_A"
# ApplyJointForce.cc in gazebosim/gz-sim gz-sim8_8.15.0: model system,
# <joint_name>, default /model/<model>/joint/<joint>/cmd_force, gz.msgs.Double.
FORCE_TOPIC = f"/model/{loop.MODEL}/joint/{JOINT}/cmd_force"
SCOPE = (
    "public freely falling four-bar; upstream dummy inertia retained; "
    "no robot CAD, wheel/ground contact, balance, controller or hardware validation"
)
MASS = {**dict.fromkeys(loop.NAMES, 1.0), "base_link": 10.0, "dummy_link": 0.1}


def world_bytes():
    root = ET.fromstring(loop.world_bytes())  # verifies upstream model and license
    model = root.find("world/model")
    anchors = [j for j in model.findall("joint") if j.findtext("parent") == "world"]
    if len(anchors) != 1:
        raise ValueError("expected exactly one world anchor")
    j = anchors[0]
    if (j.get("name"), j.get("type"), j.findtext("child")) != (
        "fix_base_to_world",
        "fixed",
        "base_link",
    ):
        raise ValueError("wrong world anchor")
    model.remove(j)
    model.append(
        ET.fromstring(f"""<plugin filename="gz-sim-apply-joint-force-system"
       name="gz::sim::systems::ApplyJointForce"><joint_name>{JOINT}</joint_name></plugin>""")
    )
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def metrics(samples, states):
    if states != ["detached", "attached"]:
        raise ValueError("not confirmed attached before capture")
    if set(samples) != set(range(TICK, END + 1, TICK)):
        raise ValueError("missing or off-lattice observations")
    gaps, twists, angles, off_axes, base_z, centers = [], [], [], [], [], []
    opposite = []
    for t in sorted(samples):
        bodies = samples[t]
        if set(bodies) != loop.NAMES:
            raise ValueError("incomplete world frame set")
        p, r = bodies["link_2"]
        q, s = bodies["dummy_link"]
        gaps.append(float(np.linalg.norm(q - (p + r.apply([0, 0, -0.25])))))
        twists.append(float((r.inv() * s).magnitude()))
        # Signed rotation in the joint's parent frame. Reject off-axis motion;
        # global attitude changes alone cannot create joint articulation.
        v = (bodies["link_1"][1].inv() * r).as_rotvec()
        angles.append(v[1])
        # A separate pair at joint_B must articulate in the opposite direction.
        # Rotating only one measured frame cannot explain both signed sweeps.
        w = (bodies["link_3"][1].inv() * bodies["link_4"][1]).as_rotvec()
        opposite.append(-w[1])
        off_axes.append(max(math.hypot(v[0], v[2]), math.hypot(w[0], w[2])))
        base_z.append(float(bodies["base_link"][0][2]))
        # Center of mass using all seven world poses and pinned inertials.
        # Only the base has a nonzero local CoM: (0, 0, 0.035) m.
        centers.append(
            sum(
                mass
                * (
                    bodies[n][0]
                    + bodies[n][1].apply([0, 0, 0.035 if n == "base_link" else 0])
                )
                for n, mass in MASS.items()
            )
            / sum(MASS.values())
        )
    secs = np.array(sorted(samples)) * 1e-9
    gravity = np.array([0, 0, -9.81])
    predicted = np.outer(0.5 * (secs**2 - secs[0] ** 2), gravity)
    errors = np.linalg.norm(centers - np.asarray(centers[0]) - predicted, axis=1)
    if not np.isfinite(
        [gaps, twists, angles, opposite, off_axes, base_z, errors]
    ).all():
        raise ValueError("nonfinite floating measurement")
    rest = REST_END // TICK
    drift = max(float(np.ptp(a[:rest])) for a in (angles, opposite))

    # Conservative across BOTH samples at BOTH ends. A single spike is not motion.
    def excursion(a, stop):
        return float(min(a[stop - 2 : stop]) - max(a[rest - 2 : rest]))

    sweep, counter_sweep = (excursion(a, len(a)) for a in (angles, opposite))
    early = min(excursion(a, RESPONSE_END // TICK) for a in (angles, opposite))
    drop = float(min(base_z[:2]) - max(base_z[-2:]))
    if max(gaps) > loop.POS_MAX or max(twists) > loop.ANG_MAX:
        raise ValueError(f"closure failed: gap={max(gaps)}, twist={max(twists)}")
    if (
        drift > DRIFT_MAX
        or min(sweep, counter_sweep) < SWEEP_MIN
        or early < RESPONSE_MIN
        or max(off_axes) > OFF_AXIS_MAX
    ):
        raise ValueError(
            f"hinge failed: drift={drift}, signed A/B={sweep}/{counter_sweep}, "
            f"early={early}, off-axis={max(off_axes)}"
        )
    if drop < DROP_MIN or max(errors) > BALLISTIC_MAX:
        raise ValueError(
            f"free fall failed: base drop={drop}, COM residual={max(errors)}"
        )
    return {
        "commanded_and_observed_states": states,
        "pose_topic": loop.TOPIC,
        "state_topic": loop.STATE,
        "sample_period_ns": TICK,
        "samples": len(samples),
        "first_ns": TICK,
        "last_ns": END,
        "joint": JOINT,
        "command_topic": FORCE_TOPIC,
        "command_type": "gz.msgs.Double",
        "command_nm": TORQUE,
        "command_evidence": "publication while paused; first applied solver tick and applied torque not measured",
        "zero_through_ns": REST_END,
        "command_window_end_ns": END,
        "zero_command_hinge_drift_rad": drift,
        "signed_internal_hinge_sweep_rad": sweep,
        "opposite_hinge_sweep_toward_negative_y_rad": counter_sweep,
        "min_both_hinge_response_by_200ms_rad": early,
        "max_off_axis_rad": max(off_axes),
        "max_closed_gap_m": max(gaps),
        "max_relative_frame_angle_rad": max(twists),
        "world_base_supported_drop_m": drop,
        "max_ballistic_com_residual_m": float(max(errors)),
        "com_source": "computed from native world poses and pinned SDF link masses and local COM offsets; not runtime inertia telemetry",
        "total_fixture_mass_kg": sum(MASS.values()),
        "criteria": {
            "scope": "internal thresholds for this public fixture at the sampled instants only",
            "max_closed_gap_m": loop.POS_MAX,
            "max_relative_frame_angle_rad": loop.ANG_MAX,
            "max_zero_command_drift_rad": DRIFT_MAX,
            "min_signed_hinge_sweep_rad": SWEEP_MIN,
            "min_each_hinge_response_rad": RESPONSE_MIN,
            "response_deadline_ns": RESPONSE_END,
            "max_off_axis_rad": OFF_AXIS_MAX,
            "min_world_base_drop_m": DROP_MIN,
            "max_ballistic_com_residual_m": BALLISTIC_MAX,
            "consecutive_endpoint_samples": 2,
        },
    }


class Excitation:
    @staticmethod
    def advertise(node):
        from gz.msgs10.double_pb2 import Double

        return {"force": node.advertise(FORCE_TOPIC, Double)}

    @staticmethod
    def unique_source(node):
        publishers, _ = node.topic_info(FORCE_TOPIC)
        return len(publishers) == 1 and publishers[0].msg_type_name == "gz.msgs.Double"

    @staticmethod
    def command(pubs, value):
        from gz.msgs10.double_pb2 import Double

        if value not in (0.0, TORQUE) or not pubs["force"].publish(Double(data=value)):
            raise RuntimeError("bounded joint command failed")

    def measure(self, step, pubs, samples, transitions):
        # Shared observer has verified reattachment at t=3 ms. No more state
        # transitions permitted. Keep zero through 100 ms, then apply torque.
        step(97, REST_END)
        self.command(pubs, TORQUE)
        step(300, END)
        self.command(pubs, 0.0)
        return metrics(samples, transitions)


def observe(deadline):
    return loop.observe(deadline, world_frame=True, end_ns=END, excitation=Excitation())


def run(out, timeout=100):
    return loop.run(
        out,
        timeout,
        build=world_bytes,
        observer_script=__file__,
        schema="duk.public.gazebo-floating-four-bar.v1",
        scope=SCOPE,
    )


if __name__ == "__main__":
    loop.main(
        run_fn=run,
        observe_fn=observe,
        description=__doc__,
        success="Saved native public floating loop:",
    )
