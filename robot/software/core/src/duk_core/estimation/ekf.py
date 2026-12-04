"""Right-error SO(3) filter with IMU propagation and rolling pseudo-measurements."""

import numpy as np

from ..spatial import so3
from ._kinematics import (
    Estimate,
    contact_gate,
    reduced_state,
    sample_interval,
    vector,
    wheel_kinematics,
)


class FloatingBaseEKF:
    """Estimate R_WB, world velocity and body-frame gyro/accelerometer biases.

    Error ordering is [right rotation, world velocity, gyro bias, accel bias].
    Process noise arguments are continuous-time standard deviations per √Hz.
    Wheel noise is the independent per-contact velocity model error (m/s).
    Additional shared gyro noise enters the joint contact measurement covariance.
    An optional initial_error offsets the nominal initial mean in these error
    coordinates for a synthetic prior draw.
    """

    slip_noise_sigma = 3.0

    def __init__(
        self,
        plant,
        *,
        initial_std,
        gyro_noise,
        acceleration_noise,
        gyro_bias_walk,
        acceleration_bias_walk,
        wheel_noise,
        slip_threshold,
        dropout_noise_factor,
        initial_orientation=(0, 0, 0),
        initial_velocity=(0, 0, 0),
        initial_position=(0, 0, 0),
        initial_gyro_bias=(0, 0, 0),
        initial_acceleration_bias=(0, 0, 0),
        contact_gyro_noise=0.0,
        use_height=False,
        initial_error=0.0,
    ):
        if (
            not np.isfinite(
                [wheel_noise, slip_threshold, dropout_noise_factor, contact_gyro_noise]
            ).all()
            or min(wheel_noise, slip_threshold) <= 0
            or dropout_noise_factor < 1
            or contact_gyro_noise < 0
        ):
            raise ValueError("Invalid wheel gating, measurement noise or dropout noise")
        self.plant = plant
        error = vector(initial_error, 12)
        self.R = so3.exp(vector(initial_orientation, 3)) @ so3.exp(-error[:3])
        self.velocity = vector(initial_velocity, 3) - error[3:6]
        self.position = vector(initial_position, 3)
        self.gyro_bias = vector(initial_gyro_bias, 3) - error[6:9]
        self.acceleration_bias = vector(initial_acceleration_bias, 3) - error[9:12]
        self.P = np.diag(vector(initial_std, 12, minimum=0) ** 2)
        self._noise = np.diag(
            np.concatenate(
                [
                    vector(x, 3, minimum=0)
                    for x in (
                        gyro_noise,
                        acceleration_noise,
                        gyro_bias_walk,
                        acceleration_bias_walk,
                    )
                ]
            )
            ** 2
        )
        self.wheel_noise = wheel_noise
        self.contact_gyro_noise = contact_gyro_noise
        self.slip_threshold = slip_threshold
        self.dropout_noise_factor = dropout_noise_factor
        self.use_height = use_height
        self._time, self._imu, self._dropout = None, None, False
        self._interval_imu = None

    def _predict(self, dt, imu, dropout):
        F = np.zeros((12, 12))
        G = np.eye(12)
        factor = self.dropout_noise_factor if dropout else 1.0
        if imu is not None:
            omega = imu.angular_rate - self.gyro_bias
            f = imu.specific_force - self.acceleration_bias
            mid = self.R @ so3.exp(omega * dt / 2)
            acceleration = mid @ f + self.plant.duk.model.gravity
            self.position += (self.velocity + dt * acceleration / 2) * dt
            self.velocity += dt * acceleration
            self.R = self.R @ so3.exp(omega * dt)
            F[:3, :3] = -so3.skew(omega)
            F[:3, 6:9] = -np.eye(3)
            F[3:6, :3] = -mid @ so3.skew(f)
            F[3:6, 9:12] = -mid
            G[3:6, 3:6] = mid
        else:
            self.position += dt * self.velocity
            factor = self.dropout_noise_factor
        transition = np.eye(12) + dt * F + (dt**2 / 2) * (F @ F)
        noise = G @ self._noise @ G.T
        self.P = transition @ self.P @ transition.T + factor**2 * dt / 2 * (
            noise + transition @ noise @ transition.T
        )

    def _state(self, encoders, rolling, R=None):
        return reduced_state(
            self.plant,
            self.R if R is None else R,
            self.position,
            self.velocity,
            self._imu.angular_rate - self.gyro_bias,
            encoders,
            rolling,
        )

    def _update(self, encoders, wheels, tangent, rolling):
        # Express the zero-velocity residual in body axes so the observation
        # stays invariant under a change of world yaw.
        indices = np.flatnonzero(rolling)
        prediction = np.concatenate(
            [self.R.T @ wheels[i].frame.R @ wheels[i].velocity for i in indices]
        )
        H = np.zeros((len(prediction), 12))
        epsilon = 1e-5  # Numerical derivative of the existing disk support geometry.
        for axis, delta in enumerate(epsilon * np.eye(3)):
            values = []
            for offset in (delta, -delta):
                rotation = self.R @ so3.exp(offset)
                state = self._state(encoders, rolling, rotation)
                moved, _ = wheel_kinematics(self.plant, state)
                values.append(
                    np.concatenate(
                        [
                            rotation.T @ moved[i].frame.R @ moved[i].velocity
                            for i in indices
                        ]
                    )
                )
            H[:, axis] = (values[0] - values[1]) / (2 * epsilon)
        H[:, 3:6] = np.tile(self.R.T, (len(indices), 1))
        H[:, 6:9] = np.concatenate(
            [-(self.R.T @ wheels[i].jacobian @ tangent[:, 3:6]) for i in indices]
        )
        measurement_covariance = np.eye(
            len(prediction)
        ) * self.wheel_noise**2 + self.contact_gyro_noise**2 * (H[:, 6:9] @ H[:, 6:9].T)
        for block, i in enumerate(indices):
            wheel = wheels[i]
            residual = self.R.T @ wheel.frame.R[:, :2] @ wheel.velocity[:2]
            rows = slice(3 * block, 3 * (block + 1))
            measurement_covariance[rows, rows] += np.outer(residual, residual)
        gain = np.linalg.solve(H @ self.P @ H.T + measurement_covariance, H @ self.P).T
        correction = -gain @ prediction
        self.R = self.R @ so3.exp(correction[:3])
        self.velocity += correction[3:6]
        self.gyro_bias += correction[6:9]
        self.acceleration_bias += correction[9:12]
        joseph = np.eye(12) - gain @ H
        covariance = joseph @ self.P @ joseph.T + gain @ measurement_covariance @ gain.T
        reset = np.eye(12)
        reset[:3, :3] = so3.right_jacobian(correction[:3])
        self.P = reset @ covariance @ reset.T

    def step(self, t, packet):
        dt = sample_interval(self._time, t, packet)
        if dt:
            interval = getattr(packet, "interval_imu", None)
            if interval is None:
                self._predict(dt, self._imu, self._dropout)
            else:
                missing = interval.sample is None
                self._predict(
                    dt, self._interval_imu if missing else interval.sample, missing
                )
                if not missing:
                    self._interval_imu = interval.sample
        if packet.imu is not None:
            self._imu = packet.imu
        self._dropout = packet.imu is None
        self._time = t
        state = None
        rolling = slip = (False, False)
        if packet.encoders is not None and self._imu is not None:
            state = self._state(packet.encoders, rolling)
            if not self._dropout and any(packet.contacts):
                wheels, tangent = wheel_kinematics(self.plant, state)
                rolling, slip = contact_gate(
                    wheels,
                    packet.contacts,
                    min(self.slip_threshold, self.slip_noise_sigma * self.wheel_noise),
                )
                if any(rolling):
                    self._update(packet.encoders, wheels, tangent, rolling)
                    state = self._state(packet.encoders, rolling)
                    if self.use_height:
                        wheels, _ = wheel_kinematics(self.plant, state)
                        self.position[2] -= np.mean(
                            [wheel.gap for wheel, use in zip(wheels, rolling) if use]
                        )
                        state = self._state(packet.encoders, rolling)
        self.P = (self.P + self.P.T) / 2
        return Estimate(
            state,
            self.R.copy(),
            self.velocity.copy(),
            rolling,
            slip,
            packet.imu is not None,
            packet.encoders is not None,
            self.gyro_bias.copy(),
            self.acceleration_bias.copy(),
            self.P.copy(),
        )
