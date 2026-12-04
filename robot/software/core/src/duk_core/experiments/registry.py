"""Explicit component factories. Importing this module registers nothing."""

from dataclasses import dataclass, field

import numpy as np

from ..contact.laws import CompliantContact
from ..contact.rigid import RigidContact
from ..contact.terrain import FlatTerrain, StepTerrain
from ..control.balance import BalanceLQR
from ..control.wbc.constraints import Limits
from ..control.wbc.controller import Supervisor, WholeBodyController
from ..control.wbc.qp import QPSolver
from ..control.wbc.tasks import Task
from ..dynamics.plant import DukPlant
from ..estimation.complementary import ComplementaryFilter
from ..estimation.ekf import FloatingBaseEKF
from ..integrators.schemes import DormandPrince45, ExplicitRK4, SemiImplicitEuler
from ..simulation.loop import TruthObserver
from ..simulation.sensors import IMU, JointEncoders, SyntheticSensors


@dataclass(frozen=True, slots=True)
class Registry:
    plants: dict = field(default_factory=dict)
    integrators: dict = field(default_factory=dict)
    controllers: dict = field(default_factory=dict)
    estimators: dict = field(default_factory=dict)
    sensors: dict = field(default_factory=dict)
    metrics: dict = field(default_factory=dict)


@dataclass(slots=True)
class ConstantController:
    torque: tuple

    def step(self, t, observation):
        return np.asarray(self.torque, dtype=float)


def _duk(model, spec):
    terrain = spec["terrain"]
    terrain_type = {"flat": FlatTerrain, "step": StepTerrain}[terrain["name"]]
    contact = spec["contact"]
    contact_type = {"rigid": RigidContact, "compliant": CompliantContact}[
        contact["name"]
    ]
    return DukPlant(
        model,
        spec["formulation"],
        terrain=terrain_type(**settings(terrain)),
        contact=contact_type(**settings(contact)),
        friction=spec["friction"],
        baumgarte=spec.get("baumgarte", (0, 0)),
    )


def settings(component):
    return {key: value for key, value in component.items() if key != "name"}


def _whole_body(plant, _period, *, limits, levels, solver=None, hierarchical=False):
    return WholeBodyController(
        plant,
        limits=Limits(**limits),
        levels=[[Task(**task) for task in level] for level in levels],
        solver=QPSolver(**(solver or {})),
        hierarchical=hierarchical,
    )


def _supervisor(plant, period, *, primary, fallback, fallback_after, recover_after):
    return Supervisor(
        _whole_body(plant, period, **primary),
        BalanceLQR(plant, period=period, **fallback),
        fallback_after=fallback_after,
        recover_after=recover_after,
    )


def _synthetic(seed, *, imu, encoders, **options):
    encoder_stream = np.random.SeedSequence(seed, spawn_key=(1,))
    return SyntheticSensors(
        IMU(seed=seed, **imu), JointEncoders(seed=encoder_stream, **encoders), **options
    )


def standard_registry():
    return Registry(
        plants={"duk": _duk},
        integrators={
            "euler": SemiImplicitEuler,
            "rk4": ExplicitRK4,
            "dopri45": DormandPrince45,
        },
        controllers={
            "constant": lambda plant, period, **kw: ConstantController(**kw),
            "balance_lqr": lambda plant, period, **kw: BalanceLQR(
                plant, period=period, **kw
            ),
            "whole_body": _whole_body,
            "supervisor": _supervisor,
        },
        estimators={
            "none": lambda plant: None,
            "complementary": ComplementaryFilter,
            "ekf": FloatingBaseEKF,
        },
        sensors={
            "none": lambda seed: None,
            "truth": lambda seed: TruthObserver(),
            "synthetic": _synthetic,
        },
    )
