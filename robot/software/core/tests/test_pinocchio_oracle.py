import numpy as np
import pytest

from duk_core.multibody.algorithms import (
    aba,
    center_of_mass,
    centroidal_momentum,
    crba,
    forward_kinematics,
    frame_jacobian,
    frame_placement,
    nonlinear_effects,
)
from duk_core.multibody.joints import FreeFlyer


def _pinocchio_model(pin, core):
    model = pin.Model()
    model.gravity.linear = core.gravity

    def placement(transform):
        return pin.SE3(transform.R, transform.p)

    ids = []
    for body in core.bodies:
        parent = 0 if body.parent == -1 else ids[body.parent]
        joint = (
            pin.JointModelFreeFlyer()
            if isinstance(body.joint, FreeFlyer)
            else pin.JointModelRevoluteUnaligned(*body.joint.axis)
        )
        index = model.addJoint(parent, joint, placement(body.placement), body.name)
        ids.append(index)
        inertia = body.inertia
        model.appendBodyToJoint(
            index,
            pin.Inertia(inertia.mass, inertia.com, inertia.I_com),
            pin.SE3.Identity(),
        )
    frames = {
        name: model.addFrame(
            pin.Frame(
                name,
                ids[frame.body],
                0,
                placement(frame.placement),
                pin.FrameType.OP_FRAME,
            )
        )
        for name, frame in core.frames.items()
    }
    return model, frames


def _assert_oracle(actual, expected):
    error = np.linalg.norm(actual - expected)
    scale = np.linalg.norm(expected)
    assert error <= 1e-9 * scale + 1e-12


def test_duk_open_tree_against_pinocchio(duk):
    pin = pytest.importorskip("pinocchio")
    core = duk.model
    model, frames = _pinocchio_model(pin, core)
    data = model.createData()
    assert (core.nq, core.nv) == (model.nq, model.nv)
    rng = np.random.default_rng(292)
    references = {
        "local": pin.ReferenceFrame.LOCAL,
        "world": pin.ReferenceFrame.WORLD,
        "local_world_aligned": pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
    }
    for _ in range(8):
        delta, v, tau = rng.normal(size=(3, core.nv))
        q = core.integrate(core.neutral(), delta)
        _assert_oracle(q, pin.integrate(model, pin.neutral(model), delta))
        upper = np.triu(pin.crba(model, data, q))
        _assert_oracle(crba(core, q), upper + np.triu(upper, 1).T)
        _assert_oracle(
            nonlinear_effects(core, q, v), pin.nonLinearEffects(model, data, q, v)
        )
        _assert_oracle(aba(core, q, v, tau), pin.aba(model, data, q, v, tau))
        _assert_oracle(
            center_of_mass(core, q).position, pin.centerOfMass(model, data, q)
        )
        _assert_oracle(
            centroidal_momentum(core, q, v),
            pin.computeCentroidalMomentum(model, data, q, v).vector,
        )

        fk = forward_kinematics(core, q, v)
        pin.computeJointJacobians(model, data, q)
        pin.updateFramePlacements(model, data)
        for name, index in frames.items():
            pose = frame_placement(core, fk, name)
            _assert_oracle(pose.p, data.oMf[index].translation)
            _assert_oracle(pose.R, data.oMf[index].rotation)
            for reference, pin_reference in references.items():
                _assert_oracle(
                    frame_jacobian(core, fk, name, reference),
                    pin.getFrameJacobian(model, data, index, pin_reference),
                )
