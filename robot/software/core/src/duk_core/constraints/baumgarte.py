"""Cut-joint forward dynamics with optional Baumgarte gains and projection."""

from dataclasses import dataclass

import numpy as np

from ..multibody.algorithms import crba, nonlinear_effects
from .loop import loop_terms


@dataclass(frozen=True, slots=True)
class ConstrainedDynamics:
    acceleration: np.ndarray
    multipliers: np.ndarray


def solve(
    mass, bias, force, velocity, terms, *, alpha=0.0, beta=0.0, pseudoinverse=False
):
    """Solve [M Gᵀ; G 0][a; −λ] with −2 alpha Gv − beta² g stabilization.

    The returned multipliers enter the tree equations as +Gᵀ λ. If enabled,
    the pseudoinverse gives a least-squares solve when the KKT matrix is singular.
    """
    if not np.isfinite([alpha, beta]).all() or min(alpha, beta) < 0:
        raise ValueError("Baumgarte gains must be finite and nonnegative")
    G = terms.G
    kkt = np.block([[mass, G.T], [G, np.zeros((len(terms.g), len(terms.g)))]])
    rhs = np.r_[
        force - bias, terms.gamma - 2 * alpha * (G @ velocity) - beta**2 * terms.g
    ]
    try:
        solution = np.linalg.solve(kkt, rhs)
    except np.linalg.LinAlgError:
        if not pseudoinverse:
            raise
        solution = np.linalg.pinv(kkt) @ rhs
    n = len(velocity)
    return ConstrainedDynamics(solution[:n], -solution[n:])


def forward_dynamics(model, q, v, actuation, effort, loops, **options):
    """Evaluate the tree and solve the acceleration-level loop constraints."""
    return solve(
        crba(model, q),
        nonlinear_effects(model, q, v),
        actuation @ effort,
        v,
        loop_terms(model, q, loops, v),
        **options,
    )


def project(model, q, v, loops, *, tolerance=1e-12, max_iterations=15):
    """Newton position projection and minimum-norm tangent velocity correction."""
    if not np.isfinite(tolerance) or tolerance <= 0 or max_iterations < 0:
        raise ValueError("Provide a positive tolerance and nonnegative iteration limit")
    loops = tuple(loops)
    for iteration in range(max_iterations + 1):
        terms = loop_terms(model, q, loops)
        if np.linalg.norm(terms.g) <= tolerance:
            correction = np.linalg.lstsq(terms.G, terms.G @ v, rcond=None)[0]
            return q, v - correction
        if iteration < max_iterations:
            delta = np.linalg.lstsq(terms.G, -terms.g, rcond=None)[0]
            q = model.integrate(q, delta)
    raise RuntimeError("Position projection did not converge")
