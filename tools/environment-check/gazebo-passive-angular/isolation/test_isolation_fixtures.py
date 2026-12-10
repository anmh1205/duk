"""Check the factor contract independently of any native physics outcome."""

import ctypes
import hashlib
import json
import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

import isolation_fixtures as fx
import pytest


def world_without_factors(sdf, solver, mode):
    # Independent structural diff: preserve LICENSE comment, order, attributes,
    # subtrees and text. Do not normalize any other settings or delete all plugins.
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.fromstring(sdf, parser=parser)
    world = root.find("world")
    solvers = world.findall("physics/dart/solver/solver_type")
    assert len(solvers) == 1 and solvers[0].text == solver
    solvers[0].text = "dantzig"
    robot = world.find("model[@name='closed_loop_demo_model']")
    detachable = robot.findall("plugin[@name='gz::sim::systems::DetachableJoint']")
    assert len(detachable) == int(mode != "open")
    if detachable:
        assert detachable[0].findtext("parent_link") == "link_2"
        assert detachable[0].findtext("child_link") == "dummy_link"
        robot.remove(detachable[0])
    return ET.canonicalize(
        ET.tostring(root, encoding="unicode"), with_comments=True, strip_text=True
    )


def test_cartesian_design():
    all_cases = fx.cases()
    assert len(all_cases) == len({c.name for c in all_cases}) == 10
    for dt in (500_000, 1_000_000):
        assert {(c.solver, c.weld_mode) for c in all_cases if c.dt_ns == dt} == {
            ("dantzig", "held"),
            ("dantzig", "cycle"),
            ("dantzig", "open"),
            ("pgs", "held"),
            ("pgs", "cycle"),
        }


def _rest_pose(node):
    return tuple(map(float, node.findtext("pose", "0 0 0 0 0 0").split()))


@pytest.mark.parametrize("c", fx.cases(), ids=lambda c: c.name)
def test_only_declared_factors_change(c):
    sdf, ledger = fx.build(c)
    src, src_decl = fx.build(fx.Case(c.dt_ns, "dantzig", "held"))
    assert world_without_factors(sdf, c.solver, c.weld_mode) == world_without_factors(
        src, "dantzig", "held"
    )
    root = ET.fromstring(sdf)
    assert root.findtext("world/physics/dart/collision_detector") == "ode"
    assert (
        root.findtext("world/physics/max_step_size")
        == {500_000: "0.0005", 1_000_000: "0.001"}[c.dt_ns]
    )
    assert root.findtext("world/gravity") == "0 0 -9.81"
    assert [n.get("name") for n in root.findall("world/model")] == [
        "ground",
        "closed_loop_demo_model",
    ]
    assert [n.get("name") for n in root.findall(".//collision") if n.get("name")] == [
        "floor",
        "tire",
    ]
    assert len(root.findall(".//joint")) == 6
    robot = root.find("world/model[@name='closed_loop_demo_model']")
    ground = root.find("world/model[@name='ground']")
    bar = robot.find("link[@name='link_4']")
    tire = bar.find("collision[@name='tire']")
    body = ground.find("link[@name='body']")
    floor = body.find("collision[@name='floor']")
    # Derive initial lateral separation from the XML frames rather than the
    # ledger or a nominal point at the tire centre. Not a swept/contact test.
    assert all(
        _rest_pose(n)[3:] == (0, 0, 0) for n in (robot, bar, ground, body, floor)
    )
    assert _rest_pose(tire)[3:] == pytest.approx((-math.pi / 2, 0, 0), abs=1e-14)
    wheel_y = sum(_rest_pose(n)[1] for n in (robot, bar, tire))
    floor_y = sum(_rest_pose(n)[1] for n in (ground, body, floor))
    width = float(tire.findtext("geometry/cylinder/length"))
    box_y = float(floor.findtext("geometry/box/size").split()[1])
    assert abs(floor_y - wheel_y) - (width + box_y) / 2 == pytest.approx(1.98)
    # Open removes only the *extra* parent, not the visible body or its
    # original parent. Losing them changes both the mass and the diagnosis.
    j = robot.find("joint[@name='joint_C']")
    assert (j.get("type"), j.findtext("parent"), j.findtext("child")) == (
        "revolute",
        "link_4",
        "dummy_link",
    )
    assert float(robot.findtext("link[@name='dummy_link']/inertial/mass")) == 0.1
    assert len(root.findall("world/plugin[@name='duk::PassiveAngularObserver']")) == 1
    assert "Public upstream model license:" in sdf
    assert ledger["stock_sdf_sha256"] == hashlib.sha256(src.encode()).hexdigest()
    assert ledger["sdf_sha256"] == hashlib.sha256(sdf.encode()).hexdigest()
    assert ledger["name"] == ledger["case"] == c.name
    assert ledger["horizon_ns"] == 240_000_000 and not ledger["acceptance"]
    assert ledger["floor_pose"][1] == 3
    assert ledger["scope"] == "DECLARED_PUBLIC_DIAGNOSTIC_INPUT_ONLY"
    assert ledger["step_batches"][:3] == [1, 3, 4]
    assert sum(ledger["step_batches"]) * c.dt_ns == 240_000_000
    assert ledger["commands_before_batch"] == (
        [None, "detach", "attach", None] if c.weld_mode == "cycle" else [None] * 4
    )
    assert ledger["expected_weld_at_batch_end"] == (
        [True, False, True, True]
        if c.weld_mode == "cycle"
        else [c.weld_mode == "held"] * 4
    )
    assert json.loads(json.dumps(ledger, allow_nan=False)) == ledger
    ignored = {
        "case",
        "name",
        "solver",
        "weld_mode",
        "sdf_sha256",
        "commands_before_batch",
        "expected_weld_at_batch_end",
    }
    assert {k: v for k, v in ledger.items() if k not in ignored} == {
        k: v for k, v in src_decl.items() if k not in ignored
    }


@pytest.mark.parametrize(
    "dt,archive_digest",
    [
        (500_000, "adccb112f5768b66479fea2240704ad2373ff15c3d18045fe86adff0410d94ed"),
        (1_000_000, "048dd01c4d5e02fca50a2e3b6ed6dc42f0bfe07467143342d35346ae125c4578"),
    ],
)
def test_archived_anchor_and_byte_minimal_changes(dt, archive_digest):
    variants = {
        (c.solver, c.weld_mode): fx.build(c)[0] for c in fx.cases() if c.dt_ns == dt
    }
    original = variants["dantzig", "cycle"]
    assert hashlib.sha256(original.encode()).hexdigest() == archive_digest
    assert original == variants["dantzig", "held"]
    assert (
        variants["pgs", "held"]
        == variants["pgs", "cycle"]
        == original.replace(">dantzig<", ">pgs<")
    )
    start = original.index(
        '      <plugin filename="libgz-sim-detachable-joint-system.so"'
    )
    stop = original.index("\n", original.index("</plugin>", start))
    assert variants["dantzig", "open"] == original[:start] + original[stop + 1 :]


@pytest.mark.parametrize(
    "case",
    [
        fx.Case(500_000.0, "pgs", "held"),
        fx.Case(2_000_000, "dantzig", "cycle"),
        fx.Case(500_000, "pgs", "open"),
        fx.Case(500_000, "dantzig", "unknown"),
    ],
)
def test_reject_unregistered_cases(case):
    with pytest.raises(ValueError, match="unregistered"):
        fx.build(case)


def test_unreviewed_source_not_imported(tmp_path):
    path = tmp_path / fx.SOURCE_REL
    path.parent.mkdir(parents=True)
    path.write_text("raise AssertionError('unreviewed source executed')")
    with pytest.raises(ValueError, match="unreviewed stock fixture"):
        fx.build(fx.cases()[0], checkout=tmp_path)


def test_changed_native_observer_rejected(tmp_path):
    path = tmp_path / fx.SOURCE_REL
    path.parent.mkdir(parents=True)
    shutil.copy(fx._checkout(None) / fx.SOURCE_REL, path)
    path.with_name("PassiveAngularObserver.cc").write_text("// replacement")
    with pytest.raises(ValueError, match="unreviewed native observer"):
        fx.build(fx.cases()[0], checkout=tmp_path)


@pytest.mark.parametrize("c", fx.cases(), ids=lambda c: c.name)
def test_native_sdformat_when_available(c, tmp_path):
    sdf, _ = fx.build(c)
    path = tmp_path / (c.name + ".sdf")
    path.write_text(sdf)
    if os.environ.get("DUK_SDF14_LIB"):
        # Same C entry point as the SDFormat14 gz sdf -k Ruby command, not a simulator.
        lib = ctypes.CDLL(os.environ["DUK_SDF14_LIB"])
        entry = lib.cmdCheck
        entry.argtypes, entry.restype = [ctypes.c_char_p], ctypes.c_int
        assert entry(os.fsencode(path)) == 0
    elif shutil.which("gz"):
        subprocess.run(["gz", "sdf", "-k", str(path)], check=True, timeout=30)
    else:
        pytest.skip("no native SDFormat checker on this host")
