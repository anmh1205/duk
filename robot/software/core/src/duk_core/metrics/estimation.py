"""Estimation errors in the reported error coordinates."""

import numpy as np


def rmse(error):
    error = np.asarray(error)
    return float(np.sqrt(np.mean(np.sum(error.reshape(len(error), -1) ** 2, axis=1))))


def nees(error, covariance):
    """One normalized squared estimation error per sample."""
    error, covariance = np.asarray(error), np.asarray(covariance)
    return np.einsum(
        "...i,...i->...", error, np.linalg.solve(covariance, error[..., None])[..., 0]
    )
