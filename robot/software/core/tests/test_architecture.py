import ast
import importlib.util
import sys
from pathlib import Path

import duk_core

_ALLOWED = {
    "spatial": {"spatial"},
    "multibody": {"spatial", "multibody"},
    "robot": {"spatial", "multibody", "robot"},
    "constraints": {"spatial", "multibody", "constraints"},
    "contact": {"spatial", "multibody", "contact"},
    "dynamics": {"spatial", "multibody", "robot", "constraints", "contact", "dynamics"},
    "integrators": {"spatial", "integrators"},
    "reduced": {"spatial", "multibody", "robot", "contact", "dynamics", "reduced"},
    "control": {"spatial", "multibody", "robot", "dynamics", "reduced", "control"},
    "estimation": {"spatial", "multibody", "robot", "contact", "estimation"},
    "simulation": {"robot", "dynamics", "integrators", "simulation"},
    "experiments": {
        "contact",
        "robot",
        "dynamics",
        "integrators",
        "control",
        "estimation",
        "simulation",
        "experiments",
    },
    "metrics": {"spatial", "dynamics", "experiments", "integrators", "metrics"},
}


def _imports(path, package):
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            yield from (name.name for name in node.names)
        elif isinstance(node, ast.ImportFrom):
            name = node.module or ""
            if node.level:
                name = importlib.util.resolve_name("." * node.level + name, package)
            yield name
            yield from (f"{name}.{alias.name}" for alias in node.names)


def test_core_layers_use_only_declared_dependencies():
    root = Path(duk_core.__file__).parent
    assert {path.parent.name for path in root.glob("*/__init__.py")} == _ALLOWED.keys()
    for owner, allowed in _ALLOWED.items():
        external = {"numpy", "scipy"} if owner in {"control", "dynamics"} else {"numpy"}
        if owner == "control":
            external.add("osqp")
        for path in (root / owner).rglob("*.py"):
            # The executable only wires components together. Library code keeps the
            # metric dependency inverted through the registry.
            dependencies = allowed
            if path == root / "experiments" / "__main__.py":
                dependencies = allowed | {"metrics"}
            package = ".".join(("duk_core", *path.parent.relative_to(root).parts))
            for target in _imports(path, package):
                top, _, submodule = target.partition(".")
                if top == "duk_core":
                    assert submodule.split(".")[0] in dependencies, (path, target)
                else:
                    assert top in sys.stdlib_module_names or top in external, (
                        path,
                        target,
                    )
