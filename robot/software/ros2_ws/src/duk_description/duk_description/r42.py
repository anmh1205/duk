"""Generate a static SDFormat model from a synthetic URDF and closure description.

A static preview represents the zero joint pose, not a simulated articulation.
In particular, removing the static flag does not produce a closed mechanism.
"""

import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

SIDES = ("right", "left")
ZERO = (0.0, 0.0, 0.0)
INERTIA = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")


def _numbers(value, n):
    data = tuple(map(float, value.split() if isinstance(value, str) else value))
    if len(data) != n or not all(map(math.isfinite, data)):
        raise ValueError(f"Expected {n} finite numbers")
    return data


def _text(values):
    return " ".join(format(x, ".16g") for x in values)


def _add(first, second):
    return tuple(a + b for a, b in zip(first, second))


def _origin(node):
    o = node.find("origin")
    return tuple(
        _numbers(o.get(k, "0 0 0"), 3) if o is not None else ZERO
        for k in ("xyz", "rpy")
    )


def _reference_positions(robot, links):
    expected = {
        f"{s}_{child}": parent
        for s in SIDES
        for child, parent in (
            ("ab", "base_link"),
            ("bc", f"{s}_ab"),
            ("cd", "base_link"),
            ("wheel", f"{s}_bc"),
        )
    }
    if set(links) != {"base_link", *expected}:
        raise ValueError("Expected the R42 base and four CAD links per side")
    by_child = {}
    for j in robot.findall("joint"):
        child = j.find("child").attrib["link"]
        parent = j.find("parent").attrib["link"]
        xyz, rpy = _origin(j)
        if (
            child in by_child
            or expected.get(child) != parent
            or j.get("type") not in ("revolute", "continuous")
            or rpy != ZERO
            or _numbers(j.find("axis").attrib["xyz"], 3) != (0, 1, 0)
        ):
            raise ValueError(f"Unsupported R42 tree joint: {j.get('name')}")
        by_child[child] = (parent, xyz)
    if set(by_child) != set(expected):
        raise ValueError("Incomplete R42 reference-pose tree")
    result = {"base_link": ZERO}
    for child in expected:
        parent, delta = by_child[child]
        result[child] = _add(result[parent], delta)
    return result


def _copy_shape(src, dst, mesh_dir):
    (shape,) = src.find("geometry")
    geom = ET.SubElement(dst, "geometry")
    node = ET.SubElement(geom, shape.tag)
    if shape.tag == "mesh":
        rel = Path(shape.attrib["filename"])
        path = (mesh_dir.parent / rel).resolve(strict=True)
        if not path.is_relative_to(mesh_dir) or not path.is_file():
            raise ValueError("Expected an existing local mesh inside meshes/")
        scale = _numbers(shape.get("scale", "1 1 1"), 3)
        if min(scale) <= 0:
            raise ValueError("Mesh scale must be positive")
        ET.SubElement(node, "uri").text = path.as_uri()
        ET.SubElement(node, "scale").text = _text(scale)
    elif shape.tag in ("box", "cylinder"):
        for key, n in (
            [("size", 3)] if shape.tag == "box" else [("radius", 1), ("length", 1)]
        ):
            dims = _numbers(shape.attrib[key], n)
            if min(dims) <= 0:
                raise ValueError(f"Invalid {shape.tag} dimensions")
            ET.SubElement(node, key).text = _text(dims)
    else:
        raise ValueError(f"Unsupported CAD shape: {shape.tag}")
    color = src.find("material/color")
    if color is not None:
        material = ET.SubElement(dst, "material")
        rgba = _text(_numbers(color.attrib["rgba"], 4))
        for component in ("ambient", "diffuse"):
            ET.SubElement(material, component).text = rgba


def _inertial(source, link):
    src = source.find("inertial")
    (mass,) = _numbers(src.find("mass").attrib["value"], 1)
    if mass <= 0:
        raise ValueError("Expected a positive CAD mass for every link")
    dst = ET.SubElement(link, "inertial")
    xyz, rpy = _origin(src)
    ET.SubElement(dst, "pose").text = _text((*xyz, *rpy))
    ET.SubElement(dst, "mass").text = _text([mass])
    tensor = ET.SubElement(dst, "inertia")
    for key in INERTIA:
        ET.SubElement(tensor, key).text = _text(
            _numbers(src.find("inertia").attrib[key], 1)
        )
    return mass


def build_r42_model(cad_dir: Path, *, mode: str = "static") -> ET.Element:
    """Build an SDF model Element for embedding in an SDFormat 1.9+ world."""
    if mode != "static":
        raise ValueError(
            "Only static reference-pose preview is qualified; no dynamic R42 model"
        )
    root = Path(cad_dir).resolve(strict=True)
    urdf = ET.parse(root / "fixture-tree.urdf").getroot()
    sidecar = json.loads((root / "fixture-closures.json").read_text(encoding="utf-8"))
    links = {link.attrib["name"]: link for link in urdf.findall("link")}
    if urdf.tag != "robot" or len(links) != len(urdf.findall("link")):
        raise ValueError("Invalid R42 robot link table")
    poses = _reference_positions(urdf, links)
    model = ET.Element("model", name="duk_r42", canonical_link="base_link")
    ET.SubElement(model, "static").text = "true"
    mesh_dir = root / "meshes"
    total_mass = 0.0
    for name, source in links.items():
        link = ET.SubElement(model, "link", name=name)
        ET.SubElement(link, "pose").text = _text((*poses[name], *ZERO))
        total_mass += _inertial(source, link)
        if len(source.findall("visual/geometry/mesh")) != 1:
            raise ValueError(f"Expected one CAD visual mesh for {name}")
        for kind in ("visual", "collision"):
            for i, obj in enumerate(source.findall(kind)):
                target = ET.SubElement(link, kind, name=obj.get("name", f"{kind}_{i}"))
                xyz, rpy = _origin(obj)
                ET.SubElement(target, "pose").text = _text((*xyz, *rpy))
                _copy_shape(obj, target, mesh_dir)
    if not math.isclose(total_mass, float(sidecar["cad_mass_kg"]), rel_tol=1e-8):
        raise ValueError("Sidecar/URDF CAD masses disagree")
    pairs = sidecar["loop_closure"]
    for s in SIDES:
        matches = [c for c in pairs if c["joint"] == f"{s}_closure_C"]
        if len(pairs) != 2 or len(matches) != 1:
            raise ValueError("Expected two distinct C pivots")
        c = matches[0]
        if (c["body0"], c["body1"], c["axis"]) != (f"{s}_bc", f"{s}_cd", "Y"):
            raise ValueError(f"Invalid {s} C pivot metadata")
        ends = []
        for n in range(2):
            link = c[f"body{n}"]
            anchor = _numbers(c[f"anchor{n}_m"], 3)
            ends.append(_add(poses[link], anchor))
            frame = ET.SubElement(model, "frame", name=f"{s}_C_{n}", attached_to=link)
            ET.SubElement(frame, "pose", relative_to=link).text = _text(
                (*anchor, *ZERO)
            )
        if math.dist(*ends) > 1e-7:
            raise ValueError(f"{s} C pivot is not closed in the CAD reference pose")
    return model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cad_dir", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    sdf = ET.Element("sdf", version="1.9")
    sdf.append(build_r42_model(args.cad_dir))
    ET.indent(sdf)
    with args.output.open("xb") as file:
        ET.ElementTree(sdf).write(file, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
