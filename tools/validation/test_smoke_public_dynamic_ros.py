"""Portable contract tests for the public dynamic bridge. Not native simulation."""

import importlib.util
import math
import os
from pathlib import Path
from types import SimpleNamespace as S

import pytest

path = (
    Path(__file__).resolve().parents[1]
    / "environment-check/smoke-public-dynamic-ros.py"
)
spec = importlib.util.spec_from_file_location("public_dynamic_ros", path)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


def pose(ns, *, freeze=False):
    t = 0 if freeze else ns * 1e-9
    out = {}
    for a, b in m.EDGES:
        xyz = (0.0, 0.0, -4.905 * t**2) if a == m.WORLD else (0.0, 0.0, 0.0)
        angle = 3 * max(0.0, t - 0.1) ** 2 if b.endswith("/link_2") else 0
        out[a, b] = (*xyz, 0.0, math.sin(angle / 2), 0.0, math.cos(angle / 2))
    return out


def trace(*, freeze=False):
    e = m.Evidence()
    for side in ("gz", "ros"):
        e.add(side, 0)
        e.add(side, 0)
        for ns in sorted(m.GRID):
            e.add(side, ns)
            e.add(side, ns, pose(ns, freeze=freeze))
    return e


def test_good_synthetic_join():
    r = trace().score()
    assert r["matched_source_ticks"] == 40 and r["matched_transform_pairs"] == 320
    assert (
        r["max_edge_translation_error_m"]
        == r["max_edge_quaternion_component_error"]
        == 0
    )
    assert r["ros_world_base_supported_drop_m"] > 0.7
    assert r["ros_signed_internal_hinge_sweep_rad"] > 0.24


@pytest.mark.parametrize("side", ["gz", "ros"])
@pytest.mark.parametrize(
    "fault", ["clock", "pose", "no_zero", "regression", "xyz", "quat", "changed_epoch"]
)
def test_integrity_rejections(side, fault):
    e = trace()
    n = 11 * m.TICK
    with pytest.raises(ValueError):
        if fault == "clock":
            e.clocks[side].remove(n)
        elif fault == "pose":
            e.poses[side].pop(n)
        elif fault == "no_zero":
            e.clocks[side].remove(0)
        elif fault == "regression":
            e.add(side, 0)
        elif fault == "changed_epoch":
            e.add(side, m.END, pose(m.END))
        else:
            k = next(iter(m.EDGES))
            old = e.poses[side][n][k]
            e.poses[side][n][k] = (
                (old[0] + 1e-12, *old[1:])
                if fault == "xyz"
                else (*old[:3], *(-x for x in old[3:]))
            )
        e.score()


def test_matching_frozen_outputs_fail():
    with pytest.raises(ValueError, match="fall/articulation"):
        trace(freeze=True).score()


def ros_message(n):
    return S(
        transforms=[
            S(
                header=S(stamp=S(sec=0, nanosec=n), frame_id=p),
                child_frame_id=c,
                transform=S(
                    translation=S(x=v[0], y=v[1], z=v[2]),
                    rotation=S(x=v[3], y=v[4], z=v[5], w=v[6]),
                ),
            )
            for (p, c), v in pose(n).items()
        ]
    )


@pytest.mark.parametrize(
    "fault",
    [
        "mixed",
        "missing",
        "wrong_parent",
        "frame_alias",
        "duplicate",
        "wall_clock",
        "bad_q",
        "nan",
        "off_grid",
        "valid",
    ],
)
def test_ros_preserves_per_transform_source(fault):
    n = m.TICK
    packet = ros_message(n)
    tf = packet.transforms[0]
    if fault == "mixed":
        tf.header.stamp.nanosec += 1_000_000
    elif fault == "missing":
        packet.transforms.pop()
    elif fault == "wrong_parent":
        tf.header.frame_id = "world"
    elif fault == "frame_alias":
        packet.transforms = packet.transforms[::-1]
        packet.transforms[-1].child_frame_id = "extra::frame"
    elif fault == "duplicate":
        packet.transforms[-1] = tf
    elif fault == "wall_clock":
        tf.header.stamp.sec = 1_700_000_000
    elif fault == "bad_q":
        tf.transform.rotation.w = 4.0
    elif fault == "nan":
        tf.transform.translation.x = math.nan
    elif fault == "off_grid":
        tf.header.stamp.nanosec += 1
    elif fault == "valid":
        packet.transforms.reverse()
        assert m.ros_packet(packet) == (n, pose(n))
        return
    with pytest.raises(ValueError):
        m.ros_packet(packet)


def test_actual_protobuf_bytes_ros_frame_mapping():
    V = pytest.importorskip("gz.msgs10.pose_v_pb2").Pose_V
    msg = V()
    n = m.TICK
    for (p, c), v in pose(n).items():
        x = msg.pose.add()
        x.header.stamp.nsec = n
        for k, val in [("frame_id", p), ("child_frame_id", c)]:
            h = x.header.data.add()
            h.key = k
            h.value.append(val.replace("/", "::"))
        x.name = c.replace("/", "::")
        x.position.x, x.position.y, x.position.z = v[:3]
        x.orientation.x, x.orientation.y, x.orientation.z, x.orientation.w = v[3:]
    assert m.native_packet(V.FromString(msg.SerializeToString())) == m.ros_packet(
        ros_message(n)
    )
    msg.pose[0].header.stamp.nsec += 1
    with pytest.raises(ValueError):
        m.native_packet(msg)


def test_real_ros_serialized_tf_message():
    TF = pytest.importorskip("tf2_msgs.msg").TFMessage
    from geometry_msgs.msg import TransformStamped
    from rclpy.serialization import deserialize_message, serialize_message

    msg = TF()
    n = m.TICK
    for (p, c), v in pose(n).items():
        x = TransformStamped()
        x.header.stamp.nanosec = n
        x.header.frame_id = p
        x.child_frame_id = c
        (
            x.transform.translation.x,
            x.transform.translation.y,
            x.transform.translation.z,
        ) = v[:3]
        (
            x.transform.rotation.x,
            x.transform.rotation.y,
            x.transform.rotation.z,
            x.transform.rotation.w,
        ) = v[3:]
        msg.transforms.append(x)
    assert m.ros_packet(deserialize_message(serialize_message(msg), TF)) == (n, pose(n))


def test_isolation_and_route_configuration(monkeypatch):
    keys = (
        "ROS_DOMAIN_ID",
        "ROS_AUTOMATIC_DISCOVERY_RANGE",
        "RMW_IMPLEMENTATION",
        "SKIP_DEFAULT_XML",
        "ROS_STATIC_PEERS",
        "ROS_DISCOVERY_SERVER",
        "CYCLONEDDS_URI",
    )
    for k in keys:
        monkeypatch.setenv(k, "from-outside")
    m.ros_environment("duk_pose_" + "a" * 32)
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    assert 50 <= int(os.environ["ROS_DOMAIN_ID"]) < 100
    assert all(k not in os.environ for k in keys[-3:])
    with pytest.raises(ValueError):
        m.ros_environment("default")
    config = m.bridge_config()
    assert len(config) == 2
    assert {(x["ros_topic_name"], x["gz_topic_name"]) for x in config} == {
        ("/clock", m.CLOCK),
        ("/tf", m.loop.TOPIC),
    }
    assert all(not x["lazy"] and x["direction"] == "GZ_TO_ROS" for x in config)


@pytest.mark.parametrize(
    "kind",
    [
        "valid",
        "other_name",
        "many_ros",
        "many_gz",
        "no_bridge_native_reader",
        "wrong_native_reader_type",
        "duplicate_ros_gid",
        "wrong_type",
        "no_gz",
        "unmatched",
        "invalid_gid",
    ],
)
def test_unique_publisher_discovery(kind):
    name = "public_bridge_fixture"

    def gz_info(t):
        gt = next(gt for gz, gt, ros, rt in m.ROUTES if t == gz)
        copies = 2 if kind == "many_gz" else 0 if kind == "no_gz" else 1
        readers = [S(msg_type_name=gt)]
        if kind != "no_bridge_native_reader":
            readers.append(
                S(msg_type_name="other" if kind == "wrong_native_reader_type" else gt)
            )
        return [S(ctrl="addr", msg_type_name=gt)] * copies, readers

    def ros_info(t):
        rt = next(rt for gz, gt, ros, rt in m.ROUTES if t == ros)
        e = S(
            node_name="foreign" if kind == "other_name" else name,
            node_namespace="/",
            topic_type="wrong" if kind == "wrong_type" else rt,
            endpoint_gid=[
                0 if kind == "invalid_gid" else 1,
                (2 if t == "/tf" or kind == "duplicate_ros_gid" else 3)
                if kind != "invalid_gid"
                else 0,
            ],
        )
        return [e] * (2 if kind == "many_ros" else 1)

    def fn():
        return m.endpoints(
            S(topic_info=gz_info),
            S(get_publishers_info_by_topic=ros_info),
            [S(get_publisher_count=lambda: 0 if kind == "unmatched" else 1)] * 2,
            name,
        )

    if kind == "valid":
        assert fn()
    elif kind in (
        "no_gz",
        "unmatched",
        "no_bridge_native_reader",
        "wrong_native_reader_type",
    ):
        assert fn() is None
    else:
        with pytest.raises(ValueError):
            fn()


@pytest.mark.parametrize(
    "fault", ["ok", "missing", "wrong_status", "duplicate", "wrong_name"]
)
def test_real_installed_package_identity(monkeypatch, fault):
    def output(command, env, deadline):
        assert command[:2] == ["dpkg-query", "-W"]
        assert env is os.environ
        rows = [f"{n}\tinstalled\t1.2.3" for n in command[3:]]
        if fault == "missing":
            rows.pop()
        elif fault == "wrong_status":
            rows[0] = rows[0].replace("installed", "config-files")
        elif fault == "duplicate":
            rows.append(rows[0])
        elif fault == "wrong_name":
            rows[0] = "foreign\tinstalled\t12"
        return "\n".join(rows)

    monkeypatch.setattr(m.h, "output", output)
    if fault == "ok":
        assert len(m.package_versions(100)) == 3
    else:
        with pytest.raises(ValueError):
            m.package_versions(100)
