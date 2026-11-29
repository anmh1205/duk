"""Convert refinement results to comparable errors and orders."""

from ..integrators.convergence import adjacent_orders


def errors_at_steps(study, quantity):
    return dict(zip(study.steps, study.metrics[quantity].errors, strict=True))


def observed_order(study, quantity):
    """Return the last defined adjacent-step estimate."""
    orders = study.metrics[quantity].orders
    return _last_defined(orders)


def observed_order_from_errors(points):
    """Recover the study's observed order from its stored (step, error) pairs."""
    return _last_defined(adjacent_orders(tuple(error for _, error in points)))


def _last_defined(orders):
    return next((value for value in reversed(orders) if value is not None), None)
