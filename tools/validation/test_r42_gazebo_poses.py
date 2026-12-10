"""Checks on synthetic Pose_V payloads, not a Gazebo runtime or CAD test."""

from copy import deepcopy
from types import SimpleNamespace as NS

import numpy as np
import pytest
from r42_gazebo_poses import LINKS, PoseFrameAdapter
from scipy.spatial.transform import Rotation

WORLD, MODEL = "duk_r42_world", "duk_r42"


class Msg(NS):
    def HasField(self, key):
        return getattr(self, key, None) is not None


def edge(parent, child, stamp, xyz, quat):
    return Msg(
        name=child,
        id=0,
        header=Msg(
            stamp=Msg(sec=stamp // 10**9, nsec=stamp % 10**9),
            data=[
                Msg(key=k, value=[v])
                for k, v in (("frame_id", parent), ("child_frame_id", child))
            ],
        ),
        position=Msg(**dict(zip("xyz", xyz, strict=True))),
        orientation=Msg(**dict(zip("xyzw", quat, strict=True))),
    )


def packet(stamp=1, *, offset=(2, -3, 4), angle=90):
    root = edge(
        WORLD,
        MODEL,
        stamp,
        offset,
        Rotation.from_euler("z", angle, degrees=True).as_quat(),
    )
    # A legitimate PosePublisher writes all links, not just the observed four.
    children = [
        edge(
            MODEL,
            f"{MODEL}::{body}",
            stamp,
            (i + 1, 1, 2),
            Rotation.from_euler("x", 30, degrees=True).as_quat(),
        )
        for i, body in enumerate((*LINKS, "base_link"))
    ]
    return Msg(pose=[*children, root])


def test_world_pose_requires_rotating_and_translating_the_link_origin():
    adapter = PoseFrameAdapter()
    for n, ang, p in ((1, 90, [2, -3, 4]), (2, 180, [-5, 2, 1])):
        sample = adapter.decode(packet(n, offset=p, angle=ang))
        assert sample["time_s"] == n * 1e-9 and adapter.last_stamp_ns == n
        assert set(sample["poses"]) == set(LINKS)
        for i, body in enumerate(LINKS):
            result = sample["poses"][body]
            shifted = [-1, i + 1, 2] if ang == 90 else [-i - 1, -1, 2]
            assert np.allclose(result["xyz_m"], np.add(p, shifted), atol=1e-12)
            # A body-x vector survives the child x rotation, then rotates
            # about model z. The body-y vector exercises the child rotation.
            r = Rotation.from_quat(result["quat_xyzw"])
            c = np.cos(np.pi / 6)
            assert r.apply([0, 1, 0]) == pytest.approx(
                [-c, 0, 0.5] if ang == 90 else [0, -c, 0.5], abs=1e-12
            )


@pytest.mark.parametrize(
    "corrupt",
    [
        lambda msg: msg.pose.pop(0),
        lambda msg: msg.pose.pop(),
        lambda msg: msg.pose.append(deepcopy(msg.pose[0])),
        lambda msg: setattr(msg.pose[0].header.stamp, "nsec", 2),
        lambda msg: setattr(msg.pose[0].header, "stamp", None),
        lambda msg: setattr(msg.pose[0], "position", None),
        lambda msg: setattr(msg.pose[0], "orientation", None),
        lambda msg: setattr(
            msg.pose[0].position, "header", Msg(stamp=Msg(sec=8, nsec=0))
        ),
        lambda msg: setattr(
            msg.pose[0].orientation,
            "header",
            Msg(data=[Msg(key="frame_id", value=["other"])]),
        ),
        lambda msg: setattr(
            msg, "header", Msg(data=[Msg(key="frame_id", value=[WORLD])])
        ),
        lambda msg: setattr(msg.pose[0].position, "x", float("nan")),
        lambda msg: setattr(msg.pose[0].orientation, "w", 0),
        lambda msg: setattr(msg.pose[0], "name", "other::left_bc"),
        lambda msg: setattr(msg.pose[0].header.data[0], "value", ["other"]),
        lambda msg: setattr(msg.pose[-1].header.data[0], "value", ["world"]),
        lambda msg: setattr(
            msg.pose[0].header.data[1], "value", ["model::left_bc", "left_bc"]
        ),
        lambda msg: msg.pose[0].header.data.append(
            deepcopy(msg.pose[0].header.data[0])
        ),
        lambda msg: setattr(msg.pose[0].header, "data", []),
        lambda msg: setattr(msg, "header", Msg(stamp=Msg(sec=0, nsec=0))),
        lambda msg: setattr(msg.pose[0].header.stamp, "nsec", -1),
        lambda msg: setattr(msg.pose[0].header.stamp, "nsec", 10**9),
    ],
)
def test_reject_malformed_packet_and_never_repair_from_next_packet(corrupt):
    adapter, msg = PoseFrameAdapter(), packet()
    corrupt(msg)
    with pytest.raises(ValueError):
        adapter.decode(msg)
    assert adapter.last_stamp_ns is None
    with pytest.raises(ValueError, match="invalidated"):
        adapter.decode(packet(3))


@pytest.mark.parametrize("later", [0, 1])
def test_time_jump_or_equal_stamp_invalidates_completed_prefix(later):
    adapter = PoseFrameAdapter()
    adapter.decode(packet(1))
    with pytest.raises(ValueError, match="timestamp"):
        adapter.decode(packet(later))
    with pytest.raises(ValueError, match="invalidated"):
        adapter.decode(packet(2))


def test_changed_entity_or_missing_extra_link_requires_new_capture():
    for change in ("entity", "roster"):
        adapter = PoseFrameAdapter()
        adapter.decode(packet())
        msg = packet(2)
        if change == "entity":
            msg.pose[0].id = 123
        else:
            msg.pose.pop(-2)
        with pytest.raises(ValueError, match="identities changed"):
            adapter.decode(msg)


def test_roster_is_order_independent_even_when_nonzero_ids_are_present():
    adapter = PoseFrameAdapter()
    first, second = packet(1), packet(2)
    for msg in (first, second):
        for i, pose in enumerate(msg.pose, start=10):
            pose.id = i
    first_sample = adapter.decode(first)
    second.pose.reverse()
    assert adapter.decode(second)["poses"] == first_sample["poses"]


def test_float_clock_cannot_collapse_distinct_integer_stamps_into_one_sample():
    adapter = PoseFrameAdapter()
    t = (2**25) * 10**9
    adapter.decode(packet(t))
    with pytest.raises(ValueError, match="unrepresentable"):
        adapter.decode(packet(t + 1))


def test_same_numeric_entity_with_two_scoped_names_is_rejected():
    msg = packet()
    msg.pose[0].id = msg.pose[1].id = 17
    with pytest.raises(ValueError, match="non-unique"):
        PoseFrameAdapter().decode(msg)


def test_duplicate_leaf_in_foreign_scope_does_not_fill_missing_link():
    msg = packet()
    child = "other::left_bc"
    msg.pose[0].name = child
    msg.pose[0].header.data[1].value = [child]
    with pytest.raises(ValueError, match="scoped"):
        PoseFrameAdapter().decode(msg)


@pytest.mark.parametrize(
    ("world", "model"), [("model", "model"), ("", "duk_r42"), ("world", "nested::r42")]
)
def test_require_distinct_top_level_names(world, model):
    with pytest.raises(ValueError):
        PoseFrameAdapter(world, model)


def test_proto_wire_roundtrip_when_gz_msgs10_available():
    # Exercise genuine generated proto3 submessage-presence behavior on hosts
    # with the vendor package, without starting a Gazebo transport node.
    cls = pytest.importorskip("gz.msgs10.pose_v_pb2").Pose_V
    reference = packet(0)
    msg = cls()
    for original in reference.pose:
        pose = msg.pose.add()
        pose.name = original.name
        pose.header.stamp.sec = 0
        pose.header.stamp.nsec = 0
        for item in original.header.data:
            pair = pose.header.data.add()
            pair.key = item.key
            pair.value.extend(item.value)
        for key in "xyz":
            setattr(pose.position, key, getattr(original.position, key))
        for key in "xyzw":
            setattr(pose.orientation, key, getattr(original.orientation, key))
    result = PoseFrameAdapter().decode(cls.FromString(msg.SerializeToString()))
    assert result == PoseFrameAdapter().decode(reference)

    # Verify these flags survive wire serialization, including zero-valued
    # scalars in present messages vs genuinely absent submessages.
    def roundtrip():
        return cls.FromString(msg.SerializeToString())

    msg.header.stamp.SetInParent()
    assert PoseFrameAdapter().decode(roundtrip()) == result
    pair = msg.header.data.add()
    pair.key = "frame_id"
    pair.value.append("unrelated")
    with pytest.raises(ValueError, match="frame declaration"):
        PoseFrameAdapter().decode(roundtrip())
    msg.ClearField("header")
    for part in (msg.pose[0].position, msg.pose[0].orientation):
        part.header.stamp.nsec = 123
        with pytest.raises(ValueError, match="component header"):
            PoseFrameAdapter().decode(roundtrip())
        part.ClearField("header")
    msg.pose[0].header.ClearField("stamp")
    with pytest.raises(ValueError, match="missing per-pose sim stamp"):
        PoseFrameAdapter().decode(roundtrip())
    msg.pose[0].header.stamp.SetInParent()
    msg.pose[0].ClearField("position")
    with pytest.raises(ValueError, match="missing pose transform"):
        PoseFrameAdapter().decode(roundtrip())


def test_exact_fixture_roster_rejects_otherwise_valid_extra_link():
    with pytest.raises(ValueError, match="exactly"):
        PoseFrameAdapter(exact_links=True).decode(packet())
    msg = packet()
    del msg.pose[-2]
    assert set(PoseFrameAdapter(exact_links=True).decode(msg)["poses"]) == set(LINKS)
