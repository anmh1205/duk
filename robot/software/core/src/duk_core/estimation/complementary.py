"""Gravity-referenced roll/pitch and slip-gated wheel odometry."""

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


class ComplementaryFilter:
    """Integrate IMU velocity and correct it with believed rolling contacts.

    The accelerometer supplies a gravity direction when its norm is near g.
    World heading and position start at caller-supplied dead-reckoning origins.
    """

    def __init__(
        self,
        plant,
        *,
        tilt_time_constant,
        acceleration_gate,
        slip_threshold,
        velocity_correction,
        initial_orientation=(0, 0, 0),
        initial_velocity=(0, 0, 0),
        initial_position=(0, 0, 0),
        use_height=False,
    ):
        if (
            not np.isfinite(
                [
                    tilt_time_constant,
                    acceleration_gate,
                    slip_threshold,
                    velocity_correction,
                ]
            ).all()
            or min(tilt_time_constant, slip_threshold) <= 0
            or acceleration_gate < 0
            or not 0 <= velocity_correction <= 1
        ):
            raise ValueError("Invalid complementary filter settings")
        self.plant = plant
        self.R = so3.exp(vector(initial_orientation, 3))
        self.velocity = vector(initial_velocity, 3)
        self.position = vector(initial_position, 3)
        self.gravity = plant.duk.model.gravity
        self.tilt_time_constant = tilt_time_constant
        self.acceleration_gate = acceleration_gate
        self.slip_threshold = slip_threshold
        self.velocity_correction = velocity_correction
        self.use_height = use_height
        self._time = self._imu = None

    def step(self, t, packet):
        dt = sample_interval(self._time, t, packet)
        if self._imu is not None:
            omega = self._imu.angular_rate
            mid = self.R @ so3.exp(omega * dt / 2)
            acceleration = mid @ self._imu.specific_force + self.gravity
            self.position += (self.velocity + dt * acceleration / 2) * dt
            self.velocity += dt * acceleration
            self.R = self.R @ so3.exp(omega * dt)
        if packet.imu is not None:
            self._imu = packet.imu
            f = packet.imu.specific_force
            g = np.linalg.norm(self.gravity)
            norm = np.linalg.norm(f)
            if norm > 0 and g > 0 and abs(norm - g) <= self.acceleration_gate:
                gain = -np.expm1(-dt / self.tilt_time_constant)
                correction = np.cross(f / norm, -self.R.T @ self.gravity / g)
                self.R = self.R @ so3.exp(gain * correction)
        self._time = t
        state = None
        rolling = slip = (False, False)
        if packet.encoders is not None and self._imu is not None:
            rate = self._imu.angular_rate
            state = reduced_state(
                self.plant,
                self.R,
                self.position,
                self.velocity,
                rate,
                packet.encoders,
                rolling,
            )
            if packet.imu is not None and any(packet.contacts):
                wheels, _ = wheel_kinematics(self.plant, state)
                rolling, slip = contact_gate(
                    wheels, packet.contacts, self.slip_threshold
                )
                accepted = [wheel for wheel, use in zip(wheels, rolling) if use]
                if accepted:
                    self.velocity -= self.velocity_correction * np.mean(
                        [wheel.frame.R @ wheel.velocity for wheel in accepted], axis=0
                    )
                    if self.use_height:
                        self.position[2] -= np.mean([wheel.gap for wheel in accepted])
                    state = reduced_state(
                        self.plant,
                        self.R,
                        self.position,
                        self.velocity,
                        rate,
                        packet.encoders,
                        rolling,
                    )
        return Estimate(
            state,
            self.R.copy(),
            self.velocity.copy(),
            rolling,
            slip,
            packet.imu is not None,
            packet.encoders is not None,
        )
