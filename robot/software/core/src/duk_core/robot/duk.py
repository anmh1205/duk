"""Assemble the open DUK tree by cutting the C pin of each four-bar."""

from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType

import numpy as np

from ..multibody.joints import FreeFlyer, Revolute
from ..multibody.model import Model
from ..spatial.inertia import SpatialInertia
from ..spatial.se3 import Transform
from ..spatial.so3 import exp
from .geometry import LegGeometry
from .parameters import SIDES, ParameterSet

_CCW = np.array([0.0, -1.0, 0.0])


@dataclass(frozen=True, slots=True)
class LegLoop:
    """Two copies of C and the torso plane in which they coincide."""

    first_frame: str
    second_frame: str
    reference_frame: str = "torso"
    axes: tuple[int, int] = (0, 2)


@dataclass(frozen=True, slots=True)
class WheelContact:
    """Wheel body index, radius (m), and positive local spin axis."""

    body: int
    radius: float
    axle_axis: np.ndarray


@dataclass(frozen=True, slots=True)
class DukModel:
    model: Model
    geometry: LegGeometry
    parameters: ParameterSet
    loops: tuple[LegLoop, LegLoop]
    wheels: tuple[WheelContact, WheelContact]
    S: np.ndarray
    body_indices: Mapping[str, int]
    q_slices: Mapping[str, slice]
    v_slices: Mapping[str, slice]


def build_duk_tree(geometry: LegGeometry, params: ParameterSet) -> DukModel:
    """Use (q_A, q_B, q_D, q_spin) = (q, β - θ_AB, δ, ψ) on either leg.

    β and δ are the torso-relative CCW B→C and D→C angles. The AB zero
    frame has θ_DA rotation and the hip axis points +y, so θ_AB = θ_DA − q.
    The carrier, wheel and rocker rotate CCW about −y. Wheel spin is
    relative to the carrier frame. Actuation columns are hip L/R, wheel L/R.
    """
    p = params.planar
    model = Model((0.0, 0.0, -p["g_m_s2"]))

    def inertia(name, com):
        i_u, i_n = params.transverse_inertias_kg_m2[name]
        return SpatialInertia(
            p[f"m_{name}_kg"], com, np.diag([i_u, p[f"I_{name}_kg_m2"], i_n])
        )

    def link_inertia(name):
        return inertia(name, [p[f"c_{name}_u_m"], 0.0, p[f"c_{name}_n_m"]])

    torso = model.add_body(
        "torso",
        -1,
        FreeFlyer(),
        Transform(),
        inertia("body", [p["c_body_x_m"], 0, p["c_body_z_m"]]),
    )
    hip, ccw = Revolute(-_CCW), Revolute(_CCW)
    hip_rotation = exp(geometry.da_angle_rad * _CCW)
    dx, dz = geometry.d_point()
    sign = 1 if geometry.bco_body.o_side_of_bc == "left" else -1
    carrier_to_wheel = Transform(p=[-geometry.bh_m, 0, sign * geometry.oh_m])
    loops, wheels = [], []
    for side, lateral in zip(SIDES, params.lateral_mounts_m):
        mount = np.array([p[f"a_{side}_x_m"], lateral, p[f"a_{side}_z_m"]])
        ab, bco, wheel, cd = (
            f"{label}_{side}" for label in ("AB", "BCO", "wheel", "CD")
        )
        a = model.add_body(
            ab, torso, hip, Transform(hip_rotation, mount), link_inertia(ab)
        )
        b = model.add_body(
            bco, a, ccw, Transform(p=[geometry.ab_m, 0, 0]), link_inertia(bco)
        )
        o = model.add_body(wheel, b, ccw, carrier_to_wheel, inertia(wheel, np.zeros(3)))
        d = model.add_body(
            cd, torso, ccw, Transform(p=mount + [dx, 0, dz]), link_inertia(cd)
        )
        first = model.add_frame(f"C_BCO_{side}", b, Transform(p=[geometry.bc_m, 0, 0]))
        second = model.add_frame(f"C_CD_{side}", d, Transform(p=[geometry.cd_m, 0, 0]))
        loops.append(LegLoop(first, second))
        wheels.append(WheelContact(o, geometry.wheel_radius_m, ccw.axis))
        model.damping[model.bodies[a].v_slice] = p[f"b_q_{side}_N_m_s"]
        model.damping[model.bodies[o].v_slice] = p[f"b_w_{side}_N_m_s"]

    q_slices = {body.name: body.q_slice for body in model.bodies}
    v_slices = {body.name: body.v_slice for body in model.bodies}
    actuation = np.zeros((model.nv, 4))
    for column, name in enumerate(("AB_L", "AB_R", "wheel_L", "wheel_R")):
        actuation[v_slices[name], column] = 1
    actuation.setflags(write=False)
    return DukModel(
        model,
        geometry,
        params,
        tuple(loops),
        tuple(wheels),
        actuation,
        MappingProxyType({body.name: i for i, body in enumerate(model.bodies)}),
        MappingProxyType(q_slices),
        MappingProxyType(v_slices),
    )
