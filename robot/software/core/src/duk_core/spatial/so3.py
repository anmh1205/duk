"""Rotation maps for SO(3) with rotation vectors in radians."""

import math

import numpy as np


def skew(v):
    """Matrix representing the cross product v × x."""
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def unskew(matrix):
    """Extract the vector from a skew matrix (ignoring its symmetric part)."""
    m = np.asarray(matrix)
    return 0.5 * np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])


def _rodrigues_terms(phi):
    x = float(np.dot(phi, phi))
    if x < 1e-6:
        return (
            1 - x / 6 + x**2 / 120,
            0.5 - x / 24 + x**2 / 720,
            1 / 6 - x / 120 + x**2 / 5040,
        )
    theta = math.sqrt(x)
    sinc = math.sin(theta) / theta
    return sinc, 2 * (math.sin(theta / 2) / theta) ** 2, (1 - sinc) / x


def exp(phi):
    """Rodrigues exponential from a rotation vector to a rotation matrix."""
    a, b, _ = _rodrigues_terms(phi)
    k = skew(phi)
    return np.eye(3) + a * k + b * (k @ k)


def log(rotation):
    """Principal rotation vector, with a deterministic axis sign at π."""
    r = np.asarray(rotation)
    s_axis = unskew(r)
    sine = np.linalg.norm(s_axis)
    cosine = (np.trace(r) - 1) / 2
    theta = math.atan2(sine, cosine)
    if cosine > 0 and sine < 1e-4:
        return s_axis * (1 + sine**2 / 6 + 3 * sine**4 / 40)
    if cosine < -0.99:
        # Symmetric Rodrigues part gives the axis even when sin(theta) vanishes.
        outer = (0.5 * (r + r.T) - cosine * np.eye(3)) / (1 - cosine)
        pivot = np.argmax(outer.diagonal())
        axis = outer[:, pivot] / math.sqrt(outer[pivot, pivot])
        if axis @ s_axis < -8 * np.finfo(float).eps:
            axis = -axis
        return theta * axis
    return (theta / sine) * s_axis


def left_jacobian(phi):
    """Left-trivialized exponential differential."""
    _, b, c = _rodrigues_terms(phi)
    k = skew(phi)
    return np.eye(3) + b * k + c * (k @ k)


def right_jacobian(phi):
    """Right-trivialized exponential differential."""
    return left_jacobian(-np.asarray(phi))


def left_jacobian_inverse(phi):
    """Inverse left Jacobian on the principal chart."""
    x = float(np.dot(phi, phi))
    if x < 1e-6:
        c = 1 / 12 + x / 720 + x**2 / 30240
    else:
        half_theta = math.sqrt(x) / 2
        c = (1 - half_theta / math.tan(half_theta)) / x
    k = skew(phi)
    return np.eye(3) - 0.5 * k + c * (k @ k)


def right_jacobian_inverse(phi):
    """Inverse right Jacobian on the principal chart."""
    return left_jacobian_inverse(-np.asarray(phi))
