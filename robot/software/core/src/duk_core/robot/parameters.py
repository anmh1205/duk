"""Explicit SI parameter sets, including their physical provenance."""

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from numbers import Real
from pathlib import Path
from types import MappingProxyType

import numpy as np

from ..spatial.inertia import SpatialInertia

STATUSES = frozenset(("identified", "measured", "cad", "synthetic_research_only"))
SIDES = ("L", "R")
LINKS = ("AB", "BCO", "CD")
BODIES = ("body",) + tuple(
    f"{link}_{side}" for side in SIDES for link in (*LINKS, "wheel")
)
_POSITIVE = {"g_m_s2"} | {
    key for name in BODIES for key in (f"m_{name}_kg", f"I_{name}_kg_m2")
}
_NONNEGATIVE = {
    key for side in SIDES for key in (f"b_q_{side}_N_m_s", f"b_w_{side}_N_m_s")
}
_LEGACY_FRICTION = {"mu_L", "mu_R"}
_SIGNED = (
    {"c_body_x_m", "c_body_z_m"}
    | {key for side in SIDES for key in (f"a_{side}_x_m", f"a_{side}_z_m")}
    | {
        f"c_{link}_{side}_{axis}_m"
        for link in LINKS
        for side in SIDES
        for axis in ("u", "n")
    }
)


def _number(value):
    if (
        isinstance(value, bool)
        or not isinstance(value, Real)
        or not math.isfinite(value)
    ):
        raise ValueError("Parameters must be finite real numbers")
    return float(value)


@dataclass(frozen=True, slots=True)
class ParameterSet:
    """Validated planar and transverse parameters, with declared provenance."""

    status: str
    planar: Mapping[str, float]
    lateral_mounts_m: tuple[float, float]
    transverse_inertias_kg_m2: Mapping[str, tuple[float, float]]
    source: str = ""

    def __post_init__(self):
        if self.status not in STATUSES:
            raise ValueError(f"Unknown parameter provenance status: {self.status!r}")
        expected = _POSITIVE | _NONNEGATIVE | _SIGNED
        if missing := expected - self.planar.keys():
            raise ValueError(f"Missing planar parameters: {', '.join(sorted(missing))}")
        # The plant takes friction from the scenario. Keep numeric legacy
        # values available to callers that inspect or bind the old planar data.
        planar = {
            key: _number(value)
            for key, value in self.planar.items()
            if key not in _LEGACY_FRICTION or value is not None
        }
        for key in _POSITIVE:
            if planar[key] <= 0:
                raise ValueError(f"{key} must be positive")
        for key in _NONNEGATIVE | _LEGACY_FRICTION.intersection(planar):
            if planar[key] < 0:
                raise ValueError(f"{key} must be nonnegative")
        lateral = tuple(map(_number, self.lateral_mounts_m))
        if len(lateral) != 2 or lateral[0] <= lateral[1]:
            raise ValueError("Provide two distinct lateral mounts in left/right order")
        if self.transverse_inertias_kg_m2.keys() != set(BODIES):
            raise ValueError("Provide transverse principal moments for every body")
        transverse = {}
        for name, pair in self.transverse_inertias_kg_m2.items():
            moments = tuple(map(_number, pair))
            if len(moments) != 2:
                raise ValueError(f"{name} requires two transverse principal moments")
            if name.startswith("wheel_") and not math.isclose(
                moments[0], moments[1], rel_tol=1e-12
            ):
                raise ValueError(f"{name} must have axisymmetric inertia")
            inertia = np.diag([moments[0], planar[f"I_{name}_kg_m2"], moments[1]])
            try:
                SpatialInertia(planar[f"m_{name}_kg"], np.zeros(3), inertia)
            except ValueError as exc:
                raise ValueError(f"{name}: {exc}") from exc
            transverse[name] = moments
        object.__setattr__(self, "planar", MappingProxyType(planar))
        object.__setattr__(self, "lateral_mounts_m", lateral)
        object.__setattr__(
            self, "transverse_inertias_kg_m2", MappingProxyType(transverse)
        )


def load_synthetic(path: str | Path) -> ParameterSet:
    """Load the planar and spatial sections of a versioned parameter fixture."""
    with Path(path).open(encoding="utf-8") as stream:
        data = json.load(stream)
    if data.get("schema_version") != 1:
        raise ValueError("Unsupported synthetic parameter schema version")
    spatial = data["spatial"]
    return ParameterSet(
        data["status"],
        data["planar"],
        spatial["lateral_mounts_m"],
        spatial["transverse_inertias_kg_m2"],
        data.get("source", ""),
    )
