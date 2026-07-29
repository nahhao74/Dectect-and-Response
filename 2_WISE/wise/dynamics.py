from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class MotorModel:
    mass_kg: float = 2.3
    motor_constant: float = 9.524614025935312e-6
    minimum_speed_rad_s: float = 150.0
    maximum_speed_rad_s: float = 1000.0
    time_constant_up_s: float = 0.0125
    time_constant_down_s: float = 0.025
    linear_drag_xy_s_inv: float = 0.0


def body_frd_to_ned(
    vector: tuple[float, float, float],
    roll: float,
    pitch: float,
    yaw: float,
) -> tuple[float, float, float]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    x, y, z = vector
    return (
        cy * cp * x + (cy * sp * sr - sy * cr) * y
        + (cy * sp * cr + sy * sr) * z,
        sy * cp * x + (sy * sp * sr + cy * cr) * y
        + (sy * sp * cr - cy * sr) * z,
        -sp * x + cp * sr * y + cp * cr * z,
    )


class NominalDynamicsProvider:
    def __init__(self, model: MotorModel = MotorModel()) -> None:
        self.model = model
        self._motor_speed: list[float] | None = None

    def reset(self) -> None:
        self._motor_speed = None

    def acceleration_xy_ned(
        self,
        motor_commands: tuple[float, float, float, float],
        attitude_rpy: tuple[float, float, float],
        dt_s: float,
        velocity_xy_ned: tuple[float, float] = (0.0, 0.0),
    ) -> tuple[float, float]:
        targets = [
            self.model.minimum_speed_rad_s
            + min(1.0, max(0.0, command))
            * (self.model.maximum_speed_rad_s - self.model.minimum_speed_rad_s)
            for command in motor_commands
        ]
        if self._motor_speed is None:
            self._motor_speed = targets
        else:
            for index, target in enumerate(targets):
                tau = (
                    self.model.time_constant_up_s
                    if target >= self._motor_speed[index]
                    else self.model.time_constant_down_s
                )
                alpha = 1.0 - math.exp(-dt_s / tau)
                self._motor_speed[index] += alpha * (
                    target - self._motor_speed[index]
                )
        thrust_n = self.model.motor_constant * sum(
            speed * speed for speed in self._motor_speed
        )
        acceleration = body_frd_to_ned(
            (0.0, 0.0, -thrust_n / self.model.mass_kg),
            *attitude_rpy,
        )
        return tuple(
            acceleration[index]
            - self.model.linear_drag_xy_s_inv * velocity_xy_ned[index]
            for index in range(2)
        )
