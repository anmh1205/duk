"""Caller-parameterized synthetic sensors with local random generators."""

from dataclasses import dataclass, replace

import numpy as np
from numpy.typing import ArrayLike

from ..dynamics.plant import DukPlant, PlantOutput
from ..robot.parameters import SIDES


@dataclass(frozen=True, slots=True)
class ImuSample:
    time: float
    angular_rate: np.ndarray
    specific_force: np.ndarray
    frame: str = "torso"


@dataclass(frozen=True, slots=True)
class EncoderSample:
    time: float
    position: np.ndarray
    velocity: np.ndarray
    joints: tuple[str, ...] = ("AB_L", "AB_R", "wheel_L", "wheel_R")


@dataclass(frozen=True, slots=True)
class ImuInterval:
    start: float
    sample: ImuSample | None


@dataclass(frozen=True, slots=True)
class SensorSample:
    imu: ImuSample | None
    encoders: EncoderSample | None
    contacts: tuple[bool, bool] = (False, False)
    interval_imu: ImuInterval | None = None


def _sensor_vector(value, count, *, nonnegative=False):
    result = np.broadcast_to(np.asarray(value, dtype=float), (count,)).copy()
    if not np.isfinite(result).all() or (nonnegative and np.any(result < 0)):
        raise ValueError(
            "Sensor bias must be finite and noise standard deviation nonnegative"
        )
    return result


def _seeded_generator(seed):
    if not isinstance(seed, (int, np.integer, np.random.SeedSequence)):
        raise ValueError("Provide an explicit integer or SeedSequence sensor seed")
    return np.random.default_rng(seed)


def sample_initial_error(seed: int, initial_std: ArrayLike) -> np.ndarray:
    """Draw the 12-state synthetic EKF prior error independently of sensor noise."""
    rng = _seeded_generator(np.random.SeedSequence(seed, spawn_key=(2,)))
    return rng.normal(scale=_sensor_vector(initial_std, 12, nonnegative=True))


class IMU:
    """Torso-origin IMU in body axes, with additive bias and white noise."""

    def __init__(
        self,
        *,
        seed: int | np.random.SeedSequence,
        gyro_noise: ArrayLike,
        acceleration_noise: ArrayLike,
        gyro_bias: ArrayLike,
        acceleration_bias: ArrayLike,
    ):
        self._rng = _seeded_generator(seed)
        self.gyro_noise = _sensor_vector(gyro_noise, 3, nonnegative=True)
        self.acceleration_noise = _sensor_vector(
            acceleration_noise, 3, nonnegative=True
        )
        self.gyro_bias = _sensor_vector(gyro_bias, 3)
        self.acceleration_bias = _sensor_vector(acceleration_bias, 3)

    def sample(
        self,
        t: float,
        plant: DukPlant,
        q: np.ndarray,
        v: np.ndarray,
        output: PlantOutput,
    ) -> ImuSample:
        torso = plant.duk.model.bodies[0].joint.transform(q[:7])
        angular = v[3:6]
        specific = (
            output.a[:3]
            + np.cross(angular, v[:3])
            - torso.R.T @ plant.duk.model.gravity
        )
        return self._noisy_sample(t, angular, specific)

    def sample_interval(self, t, plant, start, q, v):
        """Synthesize delta angle and specific-force impulse over one interval."""
        t0, q0, v0 = start
        dt = t - t0
        base = plant.duk.model.bodies[0].joint
        delta = plant.difference(q0, q)
        mid = base.transform(plant.integrate(q0, delta, 0.5)[:7]).R
        velocity0 = base.transform(q0[:7]).R @ v0[:3]
        velocity1 = base.transform(q[:7]).R @ v[:3]
        acceleration = (velocity1 - velocity0) / dt
        return self._noisy_sample(
            t, delta[3:6] / dt, mid.T @ (acceleration - plant.duk.model.gravity)
        )

    def _noisy_sample(self, t, angular, specific):
        return ImuSample(
            t,
            angular + self.gyro_bias + self._rng.normal(scale=self.gyro_noise),
            specific
            + self.acceleration_bias
            + self._rng.normal(scale=self.acceleration_noise),
        )


class JointEncoders:
    """Hip and carrier-relative wheel spin at the joints, in radians and rad/s."""

    def __init__(
        self,
        *,
        seed: int | np.random.SeedSequence,
        position_noise: ArrayLike,
        velocity_noise: ArrayLike,
        position_bias: ArrayLike,
        velocity_bias: ArrayLike,
    ):
        self._rng = _seeded_generator(seed)
        self.position_noise = _sensor_vector(position_noise, 4, nonnegative=True)
        self.velocity_noise = _sensor_vector(velocity_noise, 4, nonnegative=True)
        self.position_bias = _sensor_vector(position_bias, 4)
        self.velocity_bias = _sensor_vector(velocity_bias, 4)

    def sample(
        self, t: float, plant: DukPlant, q: np.ndarray, v: np.ndarray
    ) -> EncoderSample:
        full_q, full_v = plant.to_full(q, v)
        joints = tuple(f"{name}_{side}" for name in ("AB", "wheel") for side in SIDES)
        position = np.concatenate(
            [full_q[plant.duk.q_slices[joint]] for joint in joints]
        )
        velocity = np.concatenate(
            [full_v[plant.duk.v_slices[joint]] for joint in joints]
        )
        return EncoderSample(
            t,
            position + self.position_bias + self._rng.normal(scale=self.position_noise),
            velocity + self.velocity_bias + self._rng.normal(scale=self.velocity_noise),
            joints,
        )


@dataclass(slots=True)
class SyntheticSensors:
    imu: IMU
    encoders: JointEncoders
    contact_force_threshold: float | None = None
    imu_dropout: bool = False
    encoder_dropout: bool = False
    injected_wheel_rate: float = 0.0

    def __post_init__(self):
        value = self.contact_force_threshold
        if value is not None and (not np.isfinite(value) or value < 0):
            raise ValueError("Contact switch threshold must be finite and nonnegative")

    def sample_interval(self, t, plant, start, q, v):
        sample = (
            None
            if self.imu_dropout
            else self.imu.sample_interval(t, plant, start, q, v)
        )
        return ImuInterval(start[0], sample)

    def sample(
        self,
        t: float,
        plant: DukPlant,
        q: np.ndarray,
        v: np.ndarray,
        output: PlantOutput,
    ) -> SensorSample:
        imu = self.imu.sample(t, plant, q, v, output)
        encoders = self.encoders.sample(t, plant, q, v)
        if self.injected_wheel_rate:
            encoders = replace(
                encoders,
                velocity=encoders.velocity
                + [0, 0, self.injected_wheel_rate, self.injected_wheel_rate],
            )
        threshold = self.contact_force_threshold
        contacts = (
            (False, False)
            if threshold is None
            else tuple(bool(value > threshold) for value in output.contact_forces[:, 2])
        )
        return SensorSample(
            None if self.imu_dropout else imu,
            None if self.encoder_dropout else encoders,
            contacts,
        )
