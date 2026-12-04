"""Kinematic tree, named body-fixed frames, and generalized indexing."""

from dataclasses import dataclass

import numpy as np

from ..spatial.inertia import SpatialInertia
from ..spatial.se3 import Transform
from .joints import Joint


@dataclass(frozen=True, slots=True)
class Body:
    name: str
    parent: int
    joint: Joint
    placement: Transform
    inertia: SpatialInertia
    q_slice: slice
    v_slice: slice


@dataclass(frozen=True, slots=True)
class Frame:
    body: int
    placement: Transform


class Model:
    """Bodies in topological order; parent -1 denotes the fixed world.

    A joint placement is the pose of the joint's zero frame in its parent
    body frame. The joint transform then places the moving body in that zero
    frame. Gravity is a world acceleration and damping is in velocity order.
    """

    def __init__(self, gravity=(0.0, 0.0, 0.0)):
        self.gravity = np.array(gravity, dtype=float)
        if self.gravity.shape != (3,) or not np.isfinite(self.gravity).all():
            raise ValueError("Gravity must contain three finite world components")
        self.bodies: list[Body] = []
        self.frames: dict[str, Frame] = {}
        self.nq = self.nv = 0
        self.damping = np.zeros(0)

    def add_body(self, name, parent, joint, placement, inertia):
        """Append a body and add a same-named frame at its origin."""
        if not -1 <= parent < len(self.bodies):
            raise ValueError("Parent must be -1 or an existing body index")
        if name in self.frames:
            raise ValueError(f"Duplicate body or frame name: {name}")
        index = len(self.bodies)
        self.bodies.append(
            Body(
                name,
                parent,
                joint,
                placement,
                inertia,
                slice(self.nq, self.nq + joint.nq),
                slice(self.nv, self.nv + joint.nv),
            )
        )
        self.nq += joint.nq
        self.nv += joint.nv
        self.damping = np.r_[self.damping, np.zeros(joint.nv)]
        self.add_frame(name, index, Transform())
        return index

    def add_frame(self, name, body, placement):
        """Register a named frame with a fixed pose in its parent body."""
        if not 0 <= body < len(self.bodies):
            raise ValueError("Frame body must be an existing body index")
        if name in self.frames:
            raise ValueError(f"Duplicate body or frame name: {name}")
        self.frames[name] = Frame(body, placement)
        return name

    def neutral(self):
        q = np.empty(self.nq)
        for body in self.bodies:
            q[body.q_slice] = body.joint.neutral()
        return q

    def integrate(self, q, v, dt=1.0):
        result = np.empty(self.nq)
        for body in self.bodies:
            result[body.q_slice] = body.joint.integrate(
                q[body.q_slice], v[body.v_slice], dt
            )
        return result

    def difference(self, q0, q1):
        result = np.empty(self.nv)
        for body in self.bodies:
            s = body.q_slice
            result[body.v_slice] = body.joint.difference(q0[s], q1[s])
        return result
