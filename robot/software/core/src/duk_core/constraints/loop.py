"""Point-coincidence constraints projected into a moving reference frame."""

from collections.abc import Iterable
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from ..multibody.algorithms import (
    forward_kinematics,
    frame_classical_acceleration_bias,
    frame_jacobian,
    frame_placement,
)
from ..spatial.so3 import skew

_ALIGNED = "local_world_aligned"


class LoopSpec(Protocol):
    """Names of the two points, the projection frame, and its selected axes."""

    first_frame: str
    second_frame: str
    reference_frame: str
    axes: tuple[int, ...]


@dataclass(frozen=True, slots=True)
class LoopTerms:
    g: np.ndarray
    G: np.ndarray
    gamma: np.ndarray


def loop_terms(model, q, loops: Iterable[LoopSpec], v=None):
    """Return g, its tangent Jacobian G, and gamma = −Gdot v.

    Each residual is the selected components of R_ref.T (p_first − p_second).
    The velocity and acceleration derivatives include transport of the moving
    reference axes, including at configurations off the constraint manifold.
    """
    data = forward_kinematics(model, q, v)
    residual, jacobians, biases = [], [], []
    for loop in loops:
        first, second, reference = (
            loop.first_frame,
            loop.second_frame,
            loop.reference_frame,
        )
        delta = (
            frame_placement(model, data, first).p
            - frame_placement(model, data, second).p
        )
        axes = frame_placement(model, data, reference).R.T[list(loop.axes)]
        relative = (
            frame_jacobian(model, data, first, _ALIGNED)[:3]
            - frame_jacobian(model, data, second, _ALIGNED)[:3]
        )
        reference_angular = frame_jacobian(model, data, reference, _ALIGNED)[3:]
        residual.append(axes @ delta)
        jacobians.append(axes @ (relative + skew(delta) @ reference_angular))
        if v is None:
            biases.append(np.zeros(len(loop.axes)))
            continue
        omega = reference_angular @ v
        alpha = frame_classical_acceleration_bias(model, data, reference)[3:]
        delta_bias = (
            frame_classical_acceleration_bias(model, data, first)[:3]
            - frame_classical_acceleration_bias(model, data, second)[:3]
        )
        omega_cross = skew(omega)
        bias = (
            delta_bias
            - 2 * omega_cross @ (relative @ v)
            - skew(alpha) @ delta
            + omega_cross @ (omega_cross @ delta)
        )
        biases.append(-axes @ bias)
    if not residual:
        return LoopTerms(np.zeros(0), np.zeros((0, model.nv)), np.zeros(0))
    return LoopTerms(
        np.concatenate(residual), np.vstack(jacobians), np.concatenate(biases)
    )
