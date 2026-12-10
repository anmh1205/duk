"""Independent contracts for the public passive wheel assembly (no physics run)."""

import hashlib
import itertools
import json
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import fixtures as f
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

NAMES = {"base_link", "link_0", "link_1", "link_2", "link_3", "link_4", "dummy_link"}
ANCHORS = {
    "joint_D0": ("base_link", "link_0", (0, 0, 0)),
    "joint_A0": ("link_0", "link_1", (0, 0, 0)),
    "joint_A": ("link_1", "link_2", (0.5, 0, 0)),
    "joint_B0": ("link_0", "link_3", (0, 0, 0)),
    "joint_B": ("link_3", "link_4", (0, 0, -0.5)),
    "joint_C": ("link_4", "dummy_link", (0.5, 0, -0.5)),
    "closure": ("link_2", "dummy_link", (0.5, 0, -0.5)),
}


def transform(element):
    pose = np.fromstring(element.findtext("pose", "0 0 0 0 0 0"), sep=" ")
    assert pose.shape == (6,)
    return pose[:3], Rotation.from_euler("xyz", pose[3:]).as_matrix()


def read_body(link):
    inertial = link.find("inertial")
    m = float(inertial.findtext("mass"))
    r, R = transform(link)
    c, Q = transform(inertial)
    tensor = np.array(
        [
            [
                float(inertial.findtext("inertia/i" + "".join(sorted((a, b)))))
                for b in "xyz"
            ]
            for a in "xyz"
        ]
    )
    return m, r + R @ c, R @ Q @ tensor @ (R @ Q).T


def aggregate(bodies):
    # Compare mass and the full tensor about a common, *non-COM* reference.
    origin = np.array([0.31, -0.27, 0.08])
    M = sum(m for m, _, _ in bodies)
    c = sum(m * r for m, r, _ in bodies) / M
    inertia = np.zeros((3, 3))
    for m, r, tensor in bodies:
        dr = r - origin
        S = np.array([[0, -dr[2], dr[1]], [dr[2], 0, -dr[0]], [-dr[1], dr[0], 0]])
        inertia += tensor + m * S.T @ S
    return M, c, inertia


def reference():
    model = ET.parse(f.UPSTREAM / "model.sdf").find("model")
    bodies = [read_body(link) for link in model.findall("link")]
    mass, radius, length = 0.20, 0.12, 0.04
    axial = 0.5 * mass * radius**2
    radial = mass * (3 * radius**2 + length**2) / 12
    # Separate wheel expressed about its own COM before combining with the
    # other seven bodies. Cylinder +Z rotated about -X gives world/model +Y.
    wheel_local = np.diag([radial, radial, axial])
    R = Rotation.from_euler("x", -90, degrees=True).as_matrix()
    wheel = mass, np.array([0.65, 0, -0.54]), R @ wheel_local @ R.T
    return aggregate(bodies + [wheel])


def verify_physical(root, ledger, case):
    world = root.find("world")
    models = world.findall("model")
    assert [m.get("name") for m in models] == (
        ["ground", f.MODEL] if case.order == "ground_first" else [f.MODEL, "ground"]
    )
    robot = world.find(f"model[@name='{f.MODEL}']")
    ground = world.find("model[@name='ground']")
    assert ground.findtext("static") == "true"
    assert robot.findtext("static", "false") == "false"
    assert set(link.get("name") for link in robot.findall("link")) == NAMES
    assert set(ledger["links"]) == NAMES
    baseline = ET.parse(f.UPSTREAM / "model.sdf").find("model")
    for node in baseline.findall("link"):
        name = node.get("name")
        actual = robot.find(f"link[@name='{name}']")
        assert np.array_equal(transform(actual)[0], transform(node)[0])
        assert np.array_equal(transform(actual)[1], transform(node)[1])
        if name != "link_4":
            for actual_part, expected_part in zip(
                read_body(actual), read_body(node), strict=True
            ):
                np.testing.assert_allclose(actual_part, expected_part, rtol=0, atol=0)
    assert np.array_equal(transform(robot)[0], [0, 0, 0.72])
    assert np.array_equal(transform(robot)[1], np.eye(3))
    joints = robot.findall("joint")
    assert all(j.findtext("parent") != "world" for j in joints)
    if case.topology == "fixed":
        assert len(joints) == 6 and {j.get("type") for j in joints} == {"fixed"}
        assert {j.findtext("parent") for j in joints} == {"base_link"}
        assert {j.findtext("child") for j in joints} == NAMES - {"base_link"}
        assert robot.find("plugin[@name='gz::sim::systems::DetachableJoint']") is None
    else:
        assert [j.get("type") for j in joints].count("revolute") == 5
        assert {j.get("name") for j in joints} == set(ANCHORS) - {"closure"}
        plugin = robot.find("plugin[@name='gz::sim::systems::DetachableJoint']")
        assert plugin is not None
        for j in joints:
            p, c, point = ANCHORS[j.get("name")]
            assert (j.findtext("parent"), j.findtext("child")) == (p, c)
            child_xyz, child_R = transform(robot.find(f"link[@name='{c}']"))
            np.testing.assert_allclose(
                child_xyz + child_R @ transform(j)[0], point, atol=1e-14, rtol=0
            )
            if j.get("type") == "revolute":
                assert j.findtext("axis/xyz") == "0 1 0"
                assert [
                    float(j.findtext(k))
                    for k in ("axis/limit/lower", "axis/limit/upper")
                ] == [-3, 3]
        assert [
            plugin.findtext(k) for k in ("parent_link", "child_model", "child_link")
        ] == [
            "link_2",
            f.MODEL,
            "dummy_link",
        ]
        assert [
            plugin.findtext(k) for k in ("attach_topic", "detach_topic", "output_topic")
        ] == [
            "loop/attach",
            "loop/detach",
            "loop/state",
        ]

    links = {link.get("name"): link for link in robot.findall("link")}
    generated = aggregate([read_body(link) for link in links.values()])
    for value, expected in zip(generated, reference(), strict=True):
        np.testing.assert_allclose(value, expected, rtol=0, atol=4e-12)
    xyz, orient = transform(robot)
    np.testing.assert_allclose(
        xyz + orient @ generated[1],
        [0.07712418300653595, 0, 0.6671895424836601],
        atol=4e-12,
        rtol=0,
    )
    assert generated[0] == pytest.approx(15.3)
    for name, xml in links.items():
        rec = ledger["links"][name]
        assert rec["mass"] == float(xml.findtext("inertial/mass"))
        inertia = xml.find("inertial/inertia")
        assert rec["inertia"] == [
            float(inertia.findtext(s))
            for s in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
        ]
        for key, obj in (("inertial_pose", xml.find("inertial")), ("link_pose", xml)):
            assert (
                rec[key]
                == np.fromstring(obj.findtext("pose", "0 0 0 0 0 0"), sep=" ").tolist()
            )

    assert set(ledger["anchors"]) == set(ANCHORS)
    for name, (parent, child, model_point) in ANCHORS.items():
        a = ledger["anchors"][name]
        assert (a["parent"], a["child"]) == (parent, child)
        for side in ("parent", "child"):
            loc, R = transform(links[a[side]])
            np.testing.assert_allclose(
                loc + R @ a[side + "_xyz"], model_point, rtol=0, atol=1e-13
            )

    assert [c.get("name") for c in robot.findall(".//collision[@name]")] == ["tire"]
    assert [c.get("name") for c in ground.findall(".//collision[@name]")] == ["floor"]
    tire = links["link_4"].find("collision[@name='tire']")
    assert tire.find("surface") is None
    center_local, wheel_R = transform(tire)
    c, link_R = transform(links["link_4"])
    center_world = xyz + orient @ (c + link_R @ center_local)
    cyl = tire.find("geometry/cylinder")
    radius, width = map(float, (cyl.findtext("radius"), cyl.findtext("length")))
    np.testing.assert_allclose(
        orient @ link_R @ wheel_R @ [0, 0, 1], [0, 1, 0], atol=1e-14, rtol=0
    )
    assert (radius, width) == (0.12, 0.04)
    np.testing.assert_allclose(center_world, [0.65, 0, 0.18], atol=1e-14, rtol=0)
    floor = ground.find("link/collision")
    assert floor.find("surface") is None
    size = np.fromstring(floor.findtext("geometry/box/size"), sep=" ")
    gc, gR = transform(ground)
    np.testing.assert_allclose(gR, np.eye(3), rtol=0, atol=1e-14)
    assert (center_world[2] - radius) - (gc[2] + size[2] / 2) == pytest.approx(0.06)
    projected_margins = (
        size[:2] / 2 - abs(gc[:2] - center_world[:2]) - [radius, width / 2]
    )
    if case.ground == "near":
        np.testing.assert_allclose(projected_margins, [0.88, 0.98], atol=1e-14, rtol=0)
    else:
        # Nearest point of tire vs lateral nearest edge, distinct from margin
        # for *all* of the tire to lie inside the finite floor.
        assert abs(gc[1] - center_world[1]) - size[1] / 2 - width / 2 == pytest.approx(
            1.98
        )
    assert ledger["wheel_collision"] == f.MODEL + "::link_4::tire"
    assert ledger["floor_collision"] == "ground::body::floor"


@pytest.mark.parametrize("case", f.CASES, ids=lambda c: c.name)
def test_inputs(case):
    sdf, ledger = f.build_fixture(case)
    root = ET.fromstring(sdf)
    verify_physical(root, ledger, case)
    world = root.find("world")
    assert world.get("name") == "duk_loop_bench"
    assert case.dt_ns == round(1e9 * float(world.findtext("physics/max_step_size")))
    assert case.dt_ns in (500_000, 1_000_000)
    assert world.findtext("gravity") == "0 0 -9.81"
    assert set(p.get("name") for p in world.findall("plugin")) == {
        "gz::sim::systems::Physics",
        "gz::sim::systems::Contact",
        "duk::PassiveAngularObserver",
    }
    assert (
        world.find("plugin[@name='duk::PassiveAngularObserver']").get("filename")
        == "libduk_passive_angular_observer.so"
    )
    assert (
        world.findtext("plugin[@name='gz::sim::systems::Physics']/engine/filename")
        == "gz-physics-dartsim-plugin"
    )
    assert world.findtext("physics/dart/collision_detector") == "ode"
    assert world.findtext("physics/dart/solver/solver_type") == "dantzig"
    assert world.findtext(".//sensor/contact/topic") == "/duk_passive/contact"
    assert world.findtext(".//sensor/contact/collision") == "tire"
    assert (
        world.findtext(".//plugin[@name='gz::sim::systems::PosePublisher']/topic")
        == f.POSE_TOPIC
    )
    assert ledger["sdf_sha256"] == hashlib.sha256(sdf.encode()).hexdigest()
    assert ledger["scope"] == "DECLARED_PUBLIC_INPUT_ONLY"
    assert (f.UPSTREAM / "LICENSE").read_text() in sdf


@pytest.mark.parametrize(
    "defect",
    [
        "double_inertia",
        "world_weld",
        "missing_loop",
        "extra_collider",
        "wrong_anchor",
        "move_floor",
        "lose_wheel_tilt",
    ],
)
def test_inspection_rejects_mutations(defect):
    case = next(c for c in f.CASES if c.topology == "passive" and c.ground == "near")
    sdf, ledger = f.build_fixture(case)
    root = ET.fromstring(sdf)
    robot = root.find(f"world/model[@name='{f.MODEL}']")
    wheel = robot.find("link[@name='link_4']")
    if defect == "double_inertia":
        moment = wheel.find("inertial/inertia/ixz")
        moment.text = str(2 * float(moment.text))
    elif defect == "world_weld":
        robot.find("joint/parent").text = "world"
    elif defect == "missing_loop":
        robot.remove(robot.find("plugin[@name='gz::sim::systems::DetachableJoint']"))
    elif defect == "extra_collider":
        ET.SubElement(wheel, "collision", name="decoy")
    elif defect == "wrong_anchor":
        ledger["anchors"]["closure"]["parent_xyz"][2] *= -1
    elif defect == "move_floor":
        root.find("world/model[@name='ground']/pose").text = "0.65 3 -0.05 0 0 0"
    else:
        wheel.find("collision/pose").text = "0.4 0 -0.04 0 0 0"
    with pytest.raises(AssertionError):
        verify_physical(root, ledger, case)


def test_all_cases_matrix_and_cli(tmp_path):
    names = {c.name for c in f.CASES}
    assert len(f.CASES) == len(names) == 16
    assert {tuple((c.topology, c.ground, c.order, c.dt_ns)) for c in f.CASES} == set(
        itertools.product(
            ("fixed", "passive"),
            ("near", "offset"),
            ("robot_first", "ground_first"),
            (500_000, 1_000_000),
        )
    )
    subprocess.run([sys.executable, str(Path(f.__file__)), str(tmp_path)], check=True)
    disk = json.loads((tmp_path / "declared-fixtures.json").read_text())
    assert set(disk) == names
    assert {p.stem for p in tmp_path.glob("*.sdf")} == names
    for c in f.CASES:
        sdf, ledger = f.build_fixture(c)
        assert (tmp_path / (c.name + ".sdf")).read_bytes() == sdf.encode()
        assert disk[c.name] == ledger
        assert f.HORIZON_NS == 240_000_000 and f.HORIZON_NS % c.dt_ns == 0


def test_reject_unregistered_and_replaced_baseline(tmp_path, monkeypatch):
    with pytest.raises(ValueError, match="16 reviewed inputs"):
        f.build_fixture(f.Case("fixed", 1_100_000, "near", "ground_first"))
    for name in ("model.sdf", "LICENSE"):
        (tmp_path / name).write_bytes((f.UPSTREAM / name).read_bytes())
    monkeypatch.setattr(f, "UPSTREAM", tmp_path)
    (tmp_path / "model.sdf").write_bytes((tmp_path / "model.sdf").read_bytes() + b"\n")
    with pytest.raises(ValueError, match="upstream"):
        f.build_fixture(f.CASES[0])


@pytest.mark.parametrize("axis", ["ground", "order", "dt_ns", "topology"])
def test_paired_controls_change_only_registered_input(axis):
    # Remove only the declared difference, then compare the complete logical XML:
    # a new hidden actuator, shifted floor, differing gravity, sensor or joint fails.
    groups = {}
    for case in f.CASES:
        root = ET.fromstring(f.build_fixture(case)[0])
        world = root.find("world")
        model = world.find(f"model[@name='{f.MODEL}']")
        ground = world.find("model[@name='ground']")
        if axis == "ground":
            pose = ground.find("pose")
            fields = pose.text.split()
            fields[1] = "Y"
            pose.text = " ".join(fields)
        elif axis == "order":
            for obj in (ground, model):
                world.remove(obj)
            world.extend((ground, model))
        elif axis == "dt_ns":
            world.find("physics/max_step_size").text = "DT"
        else:
            for joint in model.findall("joint"):
                model.remove(joint)
            detach = model.find("plugin[@name='gz::sim::systems::DetachableJoint']")
            if detach is not None:
                model.remove(detach)
        key = tuple(getattr(case, k) for k in case.__dataclass_fields__ if k != axis)
        groups.setdefault(key, []).append(
            ET.canonicalize(ET.tostring(root), strip_text=True)
        )
    assert len(groups) == 8
    assert all(len(pair) == 2 and pair[0] == pair[1] for pair in groups.values())


@pytest.mark.parametrize("existing", ["regular", "symlink", "dangling"])
def test_existing_fixture_evidence_is_never_clobbered(tmp_path, existing):
    path = tmp_path / (f.CASES[0].name + ".sdf")
    original = tmp_path / "saved-output"
    original.write_bytes(b"keep prior evidence")
    if existing == "regular":
        path.write_bytes(b"keep prior evidence")
    else:
        path.symlink_to(original if existing == "symlink" else tmp_path / "absent")
    with pytest.raises(FileExistsError):
        f.write_fixture(f.CASES[0], path)
    run = subprocess.run(
        [sys.executable, str(Path(f.__file__)), str(tmp_path)],
        capture_output=True,
        text=True,
    )
    assert run.returncode != 0 and "fresh empty directory" in run.stderr
    assert original.read_bytes() == b"keep prior evidence"
    assert not (tmp_path / "declared-fixtures.json").exists()
    assert not (tmp_path / "absent").exists()
    if existing == "regular":
        assert path.read_bytes() == b"keep prior evidence"
    else:
        assert path.is_symlink()
