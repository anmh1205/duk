"""Project tree equations into any analytically lifted tangent space."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from ..multibody.algorithms import crba, nonlinear_effects


class Lift(Protocol):
    q: np.ndarray
    T: np.ndarray
    convective: np.ndarray


class CoordinateProvider(Protocol):
    def evaluate(self, y, velocity) -> Lift: ...


@dataclass(frozen=True, slots=True)
class ReducedDynamics:
    mass: np.ndarray
    bias: np.ndarray
    actuation: np.ndarray


def reduce_terms(mass, bias, actuation, tangent, convective):
    """Apply virtual work and a = T yddot + convective to the tree dynamics."""
    project = tangent.T
    return ReducedDynamics(
        project @ mass @ tangent,
        project @ (bias + mass @ convective),
        project @ actuation,
    )


def reduced_dynamics(model, provider: CoordinateProvider, y, velocity, actuation):
    """Evaluate the open tree then reduce with a generic coordinate provider."""
    lift = provider.evaluate(y, velocity)
    mass = crba(model, lift.q)
    bias = nonlinear_effects(model, lift.q, lift.T @ velocity)
    return reduce_terms(mass, bias, actuation, lift.T, lift.convective)
