"""Thin-disk wheel geometry on a horizontal support plane."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from ..multibody.algorithms import frame_classical_acceleration_bias, frame_jacobian
from ..spatial.se3 import Transform
from ..spatial.so3 import skew
from .terrain import FlatTerrain, Terrain

_NORMAL = np.array([0.0, 0.0, 1.0])


class UndefinedWheelContact(ValueError):
    """The disk does not have a unique support point or contact heading."""


class WheelSpec(Protocol):
    body: int
    radius: float
    axle_axis: np.ndarray


@dataclass(frozen=True, slots=True)
class WheelGeometry:
    point: np.ndarray
    frame: Transform
    gap: float
    jacobian: np.ndarray
    bias: np.ndarray
    contact_jacobian: np.ndarray
    contact_bias: np.ndarray
    velocity: np.ndarray


def _disk_support(axle, radius, axle_rate):
    """Lowest disk offset and its geometric rate on a horizontal support."""
    radial = _NORMAL - axle * axle[2]
    norm = np.linalg.norm(radial)
    if norm < 1e-8:
        raise UndefinedWheelContact(
            "Thin-disk contact is undefined for a vertical wheel axle"
        )
    unit = radial / norm
    radial_rate = -axle_rate * axle[2] - axle * axle_rate[2]
    return -radius * unit, -radius / norm * (radial_rate - unit * (unit @ radial_rate))


def wheel_contact(
    model,
    data,
    wheel: WheelSpec,
    z0: float | Terrain = 0.0,
    *,
    terrain: Terrain | None = None,
) -> WheelGeometry:
    """Evaluate the support point and contact kinematics using FK data.

    The frame columns are heading, lateral, and world +z. The Jacobian maps
    velocity to the material velocity at the instantaneous disk support,
    in world axes. Its bias differentiates this map as the support moves
    across the disk. Contact-frame fields include transport of the rotating
    heading axes. Terrain height is sampled at the support point. The thin
    disk assumes a locally horizontal patch, including on either side of a step.
    """
    axis = np.asarray(wheel.axle_axis)
    if (
        axis.shape != (3,)
        or not np.isclose(np.linalg.norm(axis), 1, atol=1e-12, rtol=0)
        or not np.isfinite(wheel.radius)
        or wheel.radius <= 0
    ):
        raise ValueError("Provide a unit axle axis and positive radius")
    pose = data.world_transforms[wheel.body]
    name = model.bodies[wheel.body].name
    axle = pose.R @ axis
    omega = pose.R @ data.velocities[wheel.body, 3:]
    axle_rate = skew(omega) @ axle
    bottom, bottom_rate = _disk_support(axle, wheel.radius, axle_rate)
    point = pose.p + bottom
    heading = np.cross(_NORMAL, axle)
    length = np.linalg.norm(heading)
    heading /= length
    lateral = np.array([-heading[1], heading[0], 0.0])
    rotation = np.column_stack((heading, lateral, _NORMAL))
    raw_heading_rate = np.array([-axle_rate[1], axle_rate[0], 0.0])
    heading_rate = lateral * ((raw_heading_rate @ lateral) / length)
    lateral_rate = np.array([-heading_rate[1], heading_rate[0], 0.0])
    rotation_rate = np.column_stack((heading_rate, lateral_rate, np.zeros(3)))
    j = frame_jacobian(model, data, name, "local_world_aligned")
    acceleration = frame_classical_acceleration_bias(model, data, name)
    bias = (
        acceleration[:3] - skew(bottom) @ acceleration[3:] + skew(omega) @ bottom_rate
    )
    terrain = (
        (FlatTerrain(z0) if np.isscalar(z0) else z0) if terrain is None else terrain
    )
    height = terrain.height(*point[:2])
    normal = np.asarray(terrain.normal(*point[:2]))
    if (
        not np.isfinite(height)
        or normal.shape != (3,)
        or not np.allclose(normal, _NORMAL, rtol=0, atol=1e-12)
    ):
        raise ValueError("Wheel contact requires a finite horizontal terrain patch")
    jacobian = j[:3] - skew(bottom) @ j[3:]
    velocity = pose.R @ data.velocities[wheel.body, :3] + skew(omega) @ bottom
    return WheelGeometry(
        point,
        Transform(rotation, point),
        float(point[2] - height),
        jacobian,
        bias,
        rotation.T @ jacobian,
        rotation.T @ bias + rotation_rate.T @ velocity,
        rotation.T @ velocity,
    )
