"""Height fields made of horizontal support patches for thin-disk contact."""

from dataclasses import dataclass
from typing import Protocol

import numpy as np


class Terrain(Protocol):
    def height(self, x: float, y: float) -> float: ...

    def normal(self, x: float, y: float) -> np.ndarray: ...


@dataclass(frozen=True, slots=True)
class FlatTerrain:
    z0: float = 0.0

    def __post_init__(self):
        if not np.isfinite(self.z0):
            raise ValueError("Ground height must be finite")

    def height(self, x: float, y: float) -> float:
        return self.z0

    def normal(self, x: float, y: float) -> np.ndarray:
        return np.array([0.0, 0.0, 1.0])


@dataclass(frozen=True, slots=True)
class StepTerrain:
    """Two horizontal patches. At x_s the right patch applies."""

    x_s: float
    z_left: float
    z_right: float

    def __post_init__(self):
        if not np.isfinite([self.x_s, self.z_left, self.z_right]).all():
            raise ValueError("Step location and heights must be finite")

    def height(self, x: float, y: float) -> float:
        return self.z_left if x < self.x_s else self.z_right

    def normal(self, x: float, y: float) -> np.ndarray:
        return np.array([0.0, 0.0, 1.0])
