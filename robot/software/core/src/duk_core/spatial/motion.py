"""Spatial cross products in Pinocchio [linear; angular] ordering."""

import numpy as np

from .so3 import skew


def crm(v):
    """Motion cross product matrix for a [linear; angular] twist."""
    result = np.zeros((6, 6))
    result[:3, :3] = result[3:, 3:] = skew(v[3:])
    result[:3, 3:] = skew(v[:3])
    return result


def crf(v):
    """Force cross product matrix dual to crm in [linear; angular] order."""
    return -crm(v).T
