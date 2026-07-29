from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class UioConfig:
    dt_s: float = 0.01
    bandwidth_rad_s: float = 15.0
    disturbance_limit_m_s2: float = 5.0
    disturbance_rate_limit_m_s3: float = 20.0
    startup_ramp_s: float = 0.25

    def __post_init__(self) -> None:
        if min(
            self.dt_s,
            self.bandwidth_rad_s,
            self.disturbance_limit_m_s2,
            self.disturbance_rate_limit_m_s3,
            self.startup_ramp_s,
        ) <= 0.0:
            raise ValueError("UIO parameters must be positive")

    @property
    def pole(self) -> float:
        return math.exp(-self.bandwidth_rad_s * self.dt_s)

    @property
    def gains(self) -> tuple[float, float]:
        delta = 1.0 - self.pole
        return 2.0 * delta, delta * delta / self.dt_s


@dataclass(frozen=True, slots=True)
class UioOutput:
    disturbance_xy_m_s2: tuple[float, float]
    quality: float
    valid: bool
    saturated: bool


def _limit(vector: list[float], maximum: float) -> tuple[list[float], bool]:
    norm = math.hypot(*vector)
    if norm <= maximum:
        return vector, False
    scale = maximum / norm
    return [value * scale for value in vector], True


class LipschitzUnknownInputObserver:
    """Discrete augmented observer; the current nominal model has gamma=0."""

    def __init__(self, config: UioConfig = UioConfig()) -> None:
        self.config = config
        self.reset()

    def reset(self, velocity_xy: tuple[float, float] | None = None) -> None:
        self._velocity_hat = list(velocity_xy or (0.0, 0.0))
        self._disturbance_hat = [0.0, 0.0]
        self._output = [0.0, 0.0]
        self._elapsed_s = 0.0
        self._initialized = velocity_xy is not None

    def update(
        self,
        velocity_xy: tuple[float, float],
        nominal_acceleration_xy: tuple[float, float],
        sample_is_new: bool = True,
    ) -> UioOutput:
        if not all(math.isfinite(value) for value in (
            *velocity_xy, *nominal_acceleration_xy,
        )):
            return UioOutput(tuple(self._output), 0.0, False, False)
        if not self._initialized:
            self.reset(velocity_xy)

        dt_s = self.config.dt_s
        velocity_gain, disturbance_gain = self.config.gains
        for index in range(2):
            predicted = self._velocity_hat[index] + dt_s * (
                nominal_acceleration_xy[index] + self._disturbance_hat[index]
            )
            innovation = velocity_xy[index] - predicted
            correction = innovation if sample_is_new else 0.0
            self._velocity_hat[index] = predicted + velocity_gain * correction
            self._disturbance_hat[index] += disturbance_gain * correction

        self._disturbance_hat, output_saturated = _limit(
            self._disturbance_hat,
            self.config.disturbance_limit_m_s2,
        )
        ramp = min(1.0, self._elapsed_s / self.config.startup_ramp_s)
        target = [ramp * value for value in self._disturbance_hat]
        delta, rate_limited = _limit(
            [target[index] - self._output[index] for index in range(2)],
            self.config.disturbance_rate_limit_m_s3 * dt_s,
        )
        self._output = [
            self._output[index] + delta[index] for index in range(2)
        ]
        self._elapsed_s += dt_s
        saturated = output_saturated or rate_limited
        return UioOutput(
            tuple(self._output),
            ramp * (0.5 if saturated else 1.0),
            ramp >= 1.0,
            saturated,
        )
