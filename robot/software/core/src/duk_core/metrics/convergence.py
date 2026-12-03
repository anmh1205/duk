"""Convert refinement results to comparable errors and orders."""

from ..integrators.convergence import adjacent_orders


def errors_at_steps(study, quantity):
    return dict(zip(study.steps, study.metrics[quantity].errors, strict=True))


def observed_order(study, quantity):
    """Return the fine-range observed order after two consistent ratios."""
    if any(gain is not None and gain > 1 for gain in study.damped_mode_gains):
        return None
    return _asymptotic_order(study.metrics[quantity].orders)


def observed_order_from_errors(points):
    """Recover the study's observed order from its stored (step, error) pairs."""
    return _asymptotic_order(adjacent_orders(tuple(error for _, error in points)))


def _asymptotic_order(orders):
    # The final pair involves the zero-error reference itself.
    if len(orders) < 3:
        return None
    left, right = orders[-3:-1]
    if left is None or right is None or min(left, right) <= 0:
        return None
    return right if abs(left - right) <= 0.5 else None


def max_error(study, quantity):
    errors = study.metrics[quantity].errors
    return None if None in errors else max(errors)
