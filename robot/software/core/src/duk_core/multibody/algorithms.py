"""Spatial-vector tree algorithms following Featherstone (2008).

Roy Featherstone, Rigid Body Dynamics Algorithms, Springer, 2008.
https://doi.org/10.1007/978-1-4899-7560-7
All spatial vectors use [linear; angular] order and the joint tangent bases.
"""

from dataclasses import dataclass

import numpy as np

from ..spatial.motion import crf, crm
from ..spatial.se3 import Transform
from ..spatial.so3 import skew


@dataclass(frozen=True, slots=True)
class Data:
    """Per-body forward kinematics in model order, without gravity.

    Spatial acceleration is the derivative of the local spatial velocity
    components. Classical linear acceleration includes omega × linear velocity.
    """

    world_transforms: tuple[Transform, ...]
    parent_motion: tuple[np.ndarray, ...]
    subspaces: tuple[np.ndarray, ...]
    velocities: np.ndarray
    accelerations: np.ndarray
    bias_accelerations: np.ndarray

    @property
    def classical_accelerations(self):
        result = self.accelerations.copy()
        result[:, :3] += np.cross(self.velocities[:, 3:], self.velocities[:, :3])
        return result


def _joint_kinematics(model, q):
    for body in model.bodies:
        pose = body.placement.compose(body.joint.transform(q[body.q_slice]))
        yield pose, pose.inverse().action(), body.joint.S


def forward_kinematics(model, q, v=None, a=None):
    """Forward motion recursion (Featherstone, 2008), with zero omitted rates."""
    count = len(model.bodies)
    v = np.zeros(model.nv) if v is None else np.asarray(v)
    velocities = np.zeros((count, 6))
    bias = np.zeros_like(velocities)
    joint_acceleration = None if a is None else np.zeros_like(velocities)
    transforms, parent_motion, subspaces = [], [], []
    for i, (pose, x, s) in enumerate(_joint_kinematics(model, q)):
        body = model.bodies[i]
        parent = body.parent
        vj = s @ v[body.v_slice]
        velocities[i] = vj
        if parent != -1:
            pose = transforms[parent].compose(pose)
            velocities[i] += x @ velocities[parent]
            bias[i] = x @ bias[parent] + crm(velocities[i]) @ vj
        if joint_acceleration is not None:
            joint_acceleration[i] = s @ a[body.v_slice]
            if parent != -1:
                joint_acceleration[i] += x @ joint_acceleration[parent]
        transforms.append(pose)
        parent_motion.append(x)
        subspaces.append(s)
    return Data(
        tuple(transforms),
        tuple(parent_motion),
        tuple(subspaces),
        velocities,
        bias if joint_acceleration is None else bias + joint_acceleration,
        bias,
    )


def frame_placement(model, data, frame):
    """World pose of a named frame."""
    f = model.frames[frame]
    return data.world_transforms[f.body].compose(f.placement)


def _aligned_action(body_world, body_frame):
    rotation = body_world.R
    return Transform(rotation, -rotation @ body_frame.p).action()


def frame_jacobian(model, data, frame, reference="local"):
    """Spatial Jacobian in LOCAL, WORLD, or LOCAL_WORLD_ALIGNED coordinates.

    WORLD uses the world origin, and LOCAL_WORLD_ALIGNED uses the frame
    origin with world-aligned axes, matching Pinocchio.
    """
    f = model.frames[frame]
    if reference == "local":
        action = f.placement.inverse().action()
    elif reference == "world":
        action = data.world_transforms[f.body].action()
    elif reference == "local_world_aligned":
        action = _aligned_action(data.world_transforms[f.body], f.placement)
    else:
        raise ValueError(f"Unknown Jacobian reference: {reference}")
    jacobian = np.zeros((6, model.nv))
    i = f.body
    while i != -1:
        body = model.bodies[i]
        jacobian[:, body.v_slice] = action @ data.subspaces[i]
        action = action @ data.parent_motion[i]
        i = body.parent
    return jacobian


def _frame_classical(model, data, frame, spatial):
    f = model.frames[frame]
    action = _aligned_action(data.world_transforms[f.body], f.placement)
    velocity = action @ data.velocities[f.body]
    acceleration = action @ spatial[f.body]
    acceleration[:3] += skew(velocity[3:]) @ velocity[:3]
    return acceleration


def frame_classical_acceleration(model, data, frame):
    """World-axis [origin acceleration; angular acceleration] of a fixed frame."""
    return _frame_classical(model, data, frame, data.accelerations)


def frame_classical_acceleration_bias(model, data, frame):
    """Jdot v in LOCAL_WORLD_ALIGNED coordinates."""
    return _frame_classical(model, data, frame, data.bias_accelerations)


def crba(model, q):
    """Composite rigid-body algorithm (Featherstone, 2008), both triangles."""
    kinematics = list(_joint_kinematics(model, q))
    composite = [body.inertia.matrix() for body in model.bodies]
    mass = np.zeros((model.nv, model.nv))
    for i in reversed(range(len(model.bodies))):
        body = model.bodies[i]
        _, x, s = kinematics[i]
        if body.parent != -1:
            composite[body.parent] += x.T @ composite[i] @ x
        force = composite[i] @ s
        block = s.T @ force
        mass[body.v_slice, body.v_slice] = 0.5 * (block + block.T)
        parent = body.parent
        while parent != -1:
            force = x.T @ force
            ancestor = model.bodies[parent]
            _, x, s = kinematics[parent]
            block = s.T @ force
            mass[ancestor.v_slice, body.v_slice] = block
            mass[body.v_slice, ancestor.v_slice] = block.T
            parent = ancestor.parent
    return mass


def _body_dynamics(model, q, v, f_ext):
    v = np.asarray(v)
    external = np.zeros((len(model.bodies), 6)) if f_ext is None else np.asarray(f_ext)
    if external.shape != (len(model.bodies), 6):
        raise ValueError("Supply one local spatial wrench per body")
    velocities = np.zeros_like(external, dtype=float)
    records = []
    for i, (_, x, s) in enumerate(_joint_kinematics(model, q)):
        body = model.bodies[i]
        vj = s @ v[body.v_slice]
        vi = vj if body.parent == -1 else x @ velocities[body.parent] + vj
        velocities[i] = vi
        c = np.zeros(6) if body.parent == -1 else crm(vi) @ vj
        inertia = body.inertia.matrix()
        records.append((x, s, c, inertia, crf(vi) @ (inertia @ vi) - external[i]))
    return records


def rnea(model, q, v, a, f_ext=None):
    """Recursive Newton–Euler (Featherstone, 2008), with gravity and damping.

    Optional external forces are per-body [force; torque] wrenches in body axes
    about each body origin. Positive external force reduces required effort.
    """
    records = _body_dynamics(model, q, v, f_ext)
    world = np.r_[-model.gravity, np.zeros(3)]
    accelerations, forces = [], []
    for body, (x, s, c, inertia, bias) in zip(model.bodies, records):
        parent = world if body.parent == -1 else accelerations[body.parent]
        ai = x @ parent + c + s @ a[body.v_slice]
        accelerations.append(ai)
        forces.append(inertia @ ai + bias)
    tau = model.damping * v
    for i in reversed(range(len(model.bodies))):
        body = model.bodies[i]
        x, s, *_ = records[i]
        tau[body.v_slice] += s.T @ forces[i]
        if body.parent != -1:
            forces[body.parent] += x.T @ forces[i]
    return tau


def nonlinear_effects(model, q, v):
    """Gravity, velocity-dependent forces and viscous joint damping."""
    return rnea(model, q, v, np.zeros(model.nv))


def gravity_vector(model, q):
    """Generalized force required to balance gravity."""
    return nonlinear_effects(model, q, np.zeros(model.nv))


def aba(model, q, v, tau, f_ext=None):
    """Articulated-body forward dynamics (Featherstone, 2008)."""
    records = _body_dynamics(model, q, v, f_ext)
    ia = [record[3] for record in records]
    pa = [record[4] for record in records]
    effort = np.asarray(tau) - model.damping * v
    eliminations = [None] * len(records)
    for i in reversed(range(len(records))):
        body = model.bodies[i]
        x, s, c, *_ = records[i]
        u_matrix = ia[i] @ s
        d = s.T @ u_matrix
        u = effort[body.v_slice] - s.T @ pa[i]
        eliminations[i] = (u_matrix, d, u)
        if body.parent != -1:
            gain = np.linalg.solve(d, u_matrix.T).T
            inertia = ia[i] - gain @ u_matrix.T
            bias = pa[i] + inertia @ c + gain @ u
            ia[body.parent] += x.T @ inertia @ x
            pa[body.parent] += x.T @ bias

    world = np.r_[-model.gravity, np.zeros(3)]
    spatial = []
    acceleration = np.empty(model.nv)
    for body, record, (u_matrix, d, u) in zip(model.bodies, records, eliminations):
        x, s, c, *_ = record
        parent = world if body.parent == -1 else spatial[body.parent]
        ai = x @ parent + c
        aj = np.linalg.solve(d, u - u_matrix.T @ ai)
        acceleration[body.v_slice] = aj
        spatial.append(ai + s @ aj)
    return acceleration


@dataclass(frozen=True, slots=True)
class CenterOfMass:
    position: np.ndarray
    jacobian: np.ndarray
    velocity: np.ndarray | None


def center_of_mass(model, q, v=None):
    """Compute world CoM, its linear Jacobian, and velocity when supplied."""
    data = forward_kinematics(model, q)
    position = np.zeros(3)
    jacobian = np.zeros((3, model.nv))
    total = 0.0
    for body, pose in zip(model.bodies, data.world_transforms):
        inertia = body.inertia
        p = pose.R @ inertia.com
        j = frame_jacobian(model, data, body.name, "local_world_aligned")
        position += inertia.mass * (pose.p + p)
        jacobian += inertia.mass * (j[:3] - skew(p) @ j[3:])
        total += inertia.mass
    if total == 0:
        raise ValueError("Center of mass requires at least one body")
    jacobian /= total
    return CenterOfMass(position / total, jacobian, None if v is None else jacobian @ v)


def centroidal_momentum(model, q, v):
    """World linear momentum and angular momentum about the system CoM."""
    data = forward_kinematics(model, q, v)
    momentum = np.zeros(6)
    weighted_center = np.zeros(3)
    total = 0.0
    for body, pose, velocity in zip(
        model.bodies, data.world_transforms, data.velocities
    ):
        inertia = body.inertia
        momentum += pose.dual_action() @ (inertia.matrix() @ velocity)
        weighted_center += inertia.mass * pose.act(inertia.com)
        total += inertia.mass
    if total > 0:
        momentum[3:] -= skew(weighted_center / total) @ momentum[:3]
    return momentum


def kinetic_energy(model, q, v):
    """Kinetic energy of the tree in joules."""
    return float(0.5 * np.asarray(v) @ crba(model, q) @ v)


def potential_energy(model, q):
    """Potential energy in the uniform world gravity field, in joules."""
    data = forward_kinematics(model, q)
    return float(
        -sum(
            body.inertia.mass * (model.gravity @ pose.act(body.inertia.com))
            for body, pose in zip(model.bodies, data.world_transforms)
        )
    )
