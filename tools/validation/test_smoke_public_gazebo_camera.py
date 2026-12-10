"""Unit contracts only: none of the stand-ins below are live Gazebo evidence."""

import importlib.util
import json
import os
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

SCRIPT = (
    Path(__file__).resolve().parents[1]
    / "environment-check/smoke-public-gazebo-camera.py"
)
spec = importlib.util.spec_from_file_location("camera_smoke", SCRIPT)
cam = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cam)


def frame(stamp=1, rgb=None):
    return NS(
        width=cam.WIDTH,
        height=cam.HEIGHT,
        step=cam.STRIDE,
        pixel_format_type=3,
        DESCRIPTOR=NS(
            fields_by_name={
                "pixel_format_type": NS(
                    enum_type=NS(values_by_name={"RGB_INT8": NS(number=3)})
                )
            }
        ),
        header=NS(
            HasField=lambda name: name == "stamp",
            stamp=NS(sec=0, nsec=stamp),
            data=[NS(key="frame_id", value=[cam.FRAME])],
        ),
        data=rgb
        if rgb is not None
        else bytes([0, 160, 180, 240, 110, 22]) * (cam.WIDTH * cam.HEIGHT // 2),
    )


def test_fixed_public_fixture_matches_camera_contract():
    world = ET.parse(cam.ROOT / cam.SCENE).find("world")
    assert world.get("name") == cam.WORLD
    assert not world.findall(".//uri") and not world.findall(".//include")
    assert not world.findall(".//mesh")
    assert (
        world.find("plugin[@name='gz::sim::systems::Sensors']/render_engine").text
        == "ogre2"
    )
    target = world.find("model[@name='public_wheel_leg_target']")
    assert target.findtext("static") == "true"
    assert all(
        target.find(f".//visual[@name='{n}']") is not None
        for n in ("left_wheel", "right_wheel", "body")
    )
    sensor = world.find("model[@name='fixture_camera']/link/sensor")
    assert sensor.get("type") == "camera" and sensor.findtext("topic") == cam.TOPIC
    assert sensor.findtext("camera/optical_frame_id") == cam.FRAME
    assert sensor.findtext("camera/image/format") == "R8G8B8"
    assert int(sensor.findtext("camera/image/width")) == cam.WIDTH
    assert int(sensor.findtext("camera/image/height")) == cam.HEIGHT


@pytest.mark.parametrize(
    ("field", "bad"),
    [
        ("width", 0),
        ("height", 1),
        ("step", cam.STRIDE + 4),
        ("data", b"x"),
        ("pixel_format_type", 2),
    ],
)
def test_bad_metadata_is_not_an_image(field, bad):
    msg = frame()
    setattr(msg, field, bad)
    with pytest.raises(ValueError):
        cam.checked_rgb(msg)


@pytest.mark.parametrize(
    "case", ["missing", "negative", "overflow", "frame", "duplicate"]
)
def test_reject_invalid_stamp_or_frame(case):
    msg = frame()
    if case == "missing":
        msg.header.HasField = lambda _key: False
    elif case == "negative":
        msg.header.stamp.sec = -1
    elif case == "overflow":
        msg.header.stamp.nsec = 1_000_000_000
    elif case == "frame":
        msg.header.data[0].value = ["other"]
    else:
        msg.header.data *= 2
    with pytest.raises(ValueError):
        cam.checked_rgb(msg)


def test_observation_uses_later_sensor_bytes_not_warmup():
    warm = frame(2, b"\xff" * (cam.STRIDE * cam.HEIGHT))
    later = frame(6, bytes([250, 170, 5, 8, 180, 210]) * (cam.WIDTH * cam.HEIGHT // 2))
    assert later.data != frame(3).data
    assert cam.choose_frame([frame(0), warm, frame(3), later]) == ([3, 6], later.data)


@pytest.mark.parametrize("bad_stamp", [0, 2, 3])
def test_blank_frame_cannot_hide_clock_reset_or_duplicate(bad_stamp):
    blank = frame(bad_stamp, bytes(cam.STRIDE * cam.HEIGHT))
    with pytest.raises(ValueError, match="stamp did not advance"):
        cam.choose_frame([frame(3), blank, frame(6)])


@pytest.mark.parametrize(
    "case", ["constant", "monochrome", "single", "repeated", "regressed"]
)
def test_color_and_time_gate(case):
    data = bytes([5, 7, 9]) * (cam.WIDTH * cam.HEIGHT)
    if case == "monochrome":
        data = bytes(range(256)) * (cam.STRIDE * cam.HEIGHT // 256)
        # Strong luminance variation but entirely greyscale.
        data = b"".join(bytes([v]) * 3 for v in data[: cam.WIDTH * cam.HEIGHT])
    samples = (
        [frame(1, data), frame(2, data)]
        if case in ("constant", "monochrome")
        else {
            "single": [frame(1)],
            "repeated": [frame(2), frame(2)],
            "regressed": [frame(2), frame(1)],
        }[case]
    )
    with pytest.raises(ValueError):
        cam.choose_frame(samples)


def test_png_encodes_raw_rgb_bytes_in_order():
    rgb = bytes(range(18))
    png = cam.png_rgb(rgb, 3, 2)
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    pos = 8
    chunks = {}
    while pos < len(png):
        size = struct.unpack_from(">I", png, pos)[0]
        typ = png[pos + 4 : pos + 8]
        data = png[pos + 8 : pos + 8 + size]
        assert struct.unpack_from(">I", png, pos + 8 + size)[0] == zlib.crc32(
            typ + data
        )
        chunks[typ] = data
        pos += 12 + size
    assert list(chunks) == [b"IHDR", b"IDAT", b"IEND"]
    assert struct.unpack(">IIBBBBB", chunks[b"IHDR"]) == (3, 2, 8, 2, 0, 0, 0)
    assert zlib.decompress(chunks[b"IDAT"]) == b"\0" + rgb[:9] + b"\0" + rgb[9:]


def test_wrong_size_fails_encoding():
    with pytest.raises(ValueError):
        cam.png_rgb(b"", 3, 2)


def test_evidence_published_once_only(tmp_path):
    png = cam.png_rgb(b"123", 1, 1)
    out, report = tmp_path / "frame.png", tmp_path / "frame.json"
    evidence = {"png_sha256": cam.sha(png)}
    cam.publish(out, report, png, evidence)
    assert json.loads(report.read_text()) == evidence
    assert cam.sha(out.read_bytes()) == evidence["png_sha256"]
    with pytest.raises(FileExistsError):
        cam.publish(out, report, b"invalid", {})
    assert out.read_bytes() == png


def test_rollback_if_report_destination_appears(monkeypatch, tmp_path):
    out, report = tmp_path / "frame.png", tmp_path / "frame.json"
    link = os.link

    def race(src, path):
        if path == report:
            report.write_text("original")
        link(src, path)

    monkeypatch.setattr(os, "link", race)
    with pytest.raises(FileExistsError):
        cam.publish(out, report, b"payload", {})
    assert not out.exists() and report.read_text() == "original"


def test_no_runtime_yields_no_artifacts(tmp_path):
    cmd = [
        sys.executable,
        str(SCRIPT),
        "--out",
        str(tmp_path / "camera.png"),
        "--report",
        str(tmp_path / "camera.json"),
    ]
    p = subprocess.run(
        cmd, env={**os.environ, "ROS_DISTRO": "absent"}, capture_output=True, timeout=10
    )
    assert p.returncode == 1 and b"Source ROS 2 Jazzy" in p.stderr
    assert not list(tmp_path.iterdir())


def test_gz_msgs10_wire_round_trip_preserves_full_sensor_payload():
    # Runs against Jazzy's installed messages in CI. Not a live rendering test.
    protobuf = pytest.importorskip("gz.msgs10.image_pb2")
    fixture = frame(42)
    msg = protobuf.Image(
        width=cam.WIDTH,
        height=cam.HEIGHT,
        step=cam.STRIDE,
        pixel_format_type=protobuf.RGB_INT8,
        data=fixture.data,
    )
    msg.header.stamp.nsec = 42
    msg.header.data.add(key="frame_id", value=[cam.FRAME])
    decoded = protobuf.Image.FromString(msg.SerializeToString())
    stamp, rgb = cam.checked_rgb(decoded)
    assert (stamp, rgb) == (42, fixture.data)
    png = cam.png_rgb(rgb, cam.WIDTH, cam.HEIGHT)
    size, kind = struct.unpack_from(">I4s", png, 33)
    assert kind == b"IDAT"
    rows = zlib.decompress(png[41 : 41 + size])
    stride = cam.STRIDE + 1
    assert len(rows) == cam.HEIGHT * stride
    assert rows[::stride] == bytes(cam.HEIGHT)
    assert (
        b"".join(rows[i + 1 : i + stride] for i in range(0, len(rows), stride)) == rgb
    )
