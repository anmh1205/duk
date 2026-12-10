"""Public diagnostic inputs only. Building an input does not run a simulator."""

import hashlib
import os
import types
from dataclasses import dataclass
from pathlib import Path

BASE_REV = "a5d7cc02e36e2ac25430b139bee33608e8a7abfa"
SOURCE_REL = Path("tools/environment-check/gazebo-passive-angular/fixtures.py")
SOURCE_SHA = "3da06464ea18043590549e553382ce35a0b237fd3425c58957955ac673f7bd7d"
NATIVE_OBSERVER_SHA = "35651f5274028b12ab014c4255c29aca4f2232137a5431b686d5bc85a2406d28"
BASE_SDF_SHA = {
    500_000: "adccb112f5768b66479fea2240704ad2373ff15c3d18045fe86adff0410d94ed",
    1_000_000: "048dd01c4d5e02fca50a2e3b6ed6dc42f0bfe07467143342d35346ae125c4578",
}
HORIZON_NS = 240_000_000
FACTORS = (
    ("dantzig", "held"),
    ("dantzig", "cycle"),
    ("pgs", "held"),
    ("pgs", "cycle"),
    ("dantzig", "open"),
)
DETACH_PLUGIN = """      <plugin filename="libgz-sim-detachable-joint-system.so" name="gz::sim::systems::DetachableJoint">
        <parent_link>link_2</parent_link>
        <child_model>closed_loop_demo_model</child_model>
        <child_link>dummy_link</child_link>
        <attach_topic>loop/attach</attach_topic>
        <detach_topic>loop/detach</detach_topic>
        <output_topic>loop/state</output_topic>
      </plugin>
"""


@dataclass(frozen=True)
class Case:
    dt_ns: int
    solver: str
    weld_mode: str

    @property
    def name(self):
        return f"offset-{self.dt_ns}ns-{self.solver}-{self.weld_mode}"


def cases():
    return tuple(Case(t, s, w) for t in BASE_SDF_SHA for s, w in FACTORS)


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def _checkout(root):
    if root is not None:
        return Path(root).resolve()
    if "DUK_DIAGNOSTIC_CHECKOUT" in os.environ:
        return Path(os.environ["DUK_DIAGNOSTIC_CHECKOUT"]).resolve()
    for start in (Path(__file__).resolve().parent, Path.cwd()):
        for parent in (start, *start.parents):
            if (parent / SOURCE_REL).is_file():
                return parent
    raise ValueError(
        "provide checkout= or DUK_DIAGNOSTIC_CHECKOUT for the pinned public fixture"
    )


def _stock(checkout):
    path = _checkout(checkout) / SOURCE_REL
    data = path.read_bytes()
    if _sha(data) != SOURCE_SHA:
        raise ValueError("unreviewed stock fixture generator")
    if (
        _sha(path.with_name("PassiveAngularObserver.cc").read_bytes())
        != NATIVE_OBSERVER_SHA
    ):
        raise ValueError("unreviewed native observer source")
    # Execute exactly the verified bytes, never a stale .pyc or a sibling named fixtures.
    # The original emitter independently pins its MIT notice and upstream SDF.
    module = types.ModuleType("pinned_public_offset_fixture")
    module.__file__ = str(path)
    exec(compile(data, str(path), "exec", dont_inherit=True), module.__dict__)  # noqa: S102 -- SHA-pinned bytes only
    return module


def _single(sdf, old, new):
    if sdf.count(old) != 1:
        raise ValueError("expected exactly one pinned SDF fragment")
    return sdf.replace(old, new)


def build(case, *, checkout=None):
    """Return deterministic (SDF text, JSON-safe declaration); never observed data."""
    if type(case) is not Case or type(case.dt_ns) is not int or case not in cases():
        raise ValueError("unregistered diagnostic case")
    stock = _stock(checkout)
    raw, base = stock.build_fixture(
        stock.Case("passive", case.dt_ns, "offset", "ground_first")
    )
    raw_sha = _sha(raw.encode())
    if raw_sha != BASE_SDF_SHA[case.dt_ns] or raw_sha != base["sdf_sha256"]:
        raise ValueError("baseline SDF bytes differ from pinned public input")
    sdf = raw
    if case.solver == "pgs":
        sdf = _single(
            sdf, "<solver_type>dantzig</solver_type>", "<solver_type>pgs</solver_type>"
        )
    if case.weld_mode == "open":
        sdf = _single(sdf, DETACH_PLUGIN, "")
    steps = HORIZON_NS // case.dt_ns
    cycle = case.weld_mode == "cycle"
    ledger = {
        **base,
        "scope": "DECLARED_PUBLIC_DIAGNOSTIC_INPUT_ONLY",
        "acceptance": False,
        "stock_fixture_revision": BASE_REV,
        "stock_fixture_sha256": SOURCE_SHA,
        "required_native_observer_source_sha256": NATIVE_OBSERVER_SHA,
        "stock_case": base["case"],
        "stock_sdf_sha256": raw_sha,
        "sdf_sha256": _sha(sdf.encode()),
        "case": case.name,
        "name": case.name,
        "solver": case.solver,
        "weld_mode": case.weld_mode,
        "step_batches": [1, 3, 4, steps - 8],
        "commands_before_batch": [
            None,
            "detach" if cycle else None,
            "attach" if cycle else None,
            None,
        ],
        "expected_weld_at_batch_end": [True, False, True, True]
        if cycle
        else [case.weld_mode == "held"] * 4,
        "native_clock_required": True,
        "horizon_ns": HORIZON_NS,
    }
    return sdf, ledger
