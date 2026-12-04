"""Estimation errors in the reported error coordinates."""

import numpy as np


def rmse(error):
    error = np.asarray(error)
    return float(np.sqrt(np.mean(np.sum(error.reshape(len(error), -1) ** 2, axis=1))))


def nees(error, covariance):
    """One normalized squared error per sample, or NaN without a positive prior."""
    error, covariance = np.asarray(error), np.asarray(covariance)
    values, basis = np.linalg.eigh(covariance)
    scale = np.max(np.abs(values), axis=-1, keepdims=True)
    positive = values > np.finfo(float).eps * error.shape[-1] * scale
    rotated = (np.swapaxes(basis, -1, -2) @ error[..., None])[..., 0]
    scores = np.sum(rotated**2 / np.where(positive, values, 1.0), axis=-1)
    return np.where(np.all(positive, axis=-1), scores, np.nan)
