from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class HgdoConfig:
    dt_s: float = 0.01
    epsilon: float = 0.2
    alpha_1: float = 2.0
    alpha_2: float = 1.0
    innovation_limit_m_s: float = 0.5
    disturbance_limit_m_s2: float = 5.0
    disturbance_rate_limit_m_s3: float = 20.0
    startup_ramp_s: float = 0.25

    def __post_init__(self) -> None:
        if min(
            self.dt_s, self.epsilon, self.alpha_1, self.alpha_2,
            self.innovation_limit_m_s, self.disturbance_limit_m_s2,
            self.disturbance_rate_limit_m_s3, self.startup_ramp_s,
        ) <= 0.0:
            raise ValueError("HGDO parameters must be positive")


@dataclass(frozen=True, slots=True)
class HgdoOutput:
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


class HighGainDisturbanceObserver:
    def __init__(self, config: HgdoConfig = HgdoConfig()) -> None:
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
    ) -> HgdoOutput:
        if not all(math.isfinite(value) for value in (
            *velocity_xy, *nominal_acceleration_xy,
        )):
            return HgdoOutput(tuple(self._output), 0.0, False, False)
        if not self._initialized:
            self.reset(velocity_xy)

        dt_s = self.config.dt_s
        innovation = (
            [
                velocity_xy[index] - self._velocity_hat[index]
                for index in range(2)
            ]
            if sample_is_new else [0.0, 0.0]
        )
        innovation, innovation_saturated = _limit(
            innovation, self.config.innovation_limit_m_s,
        )
        velocity_gain = self.config.alpha_1 / self.config.epsilon
        disturbance_gain = self.config.alpha_2 / self.config.epsilon**2
        for index in range(2):
            self._velocity_hat[index] += dt_s * (
                nominal_acceleration_xy[index]
                + self._disturbance_hat[index]
                + velocity_gain * innovation[index]
            )
            self._disturbance_hat[index] += (
                dt_s * disturbance_gain * innovation[index]
            )
        self._disturbance_hat, output_saturated = _limit(
            self._disturbance_hat, self.config.disturbance_limit_m_s2,
        )
        ramp = min(1.0, self._elapsed_s / self.config.startup_ramp_s)
        target = [ramp * value for value in self._disturbance_hat]
        delta, rate_limited = _limit([
            target[index] - self._output[index] for index in range(2)
        ], self.config.disturbance_rate_limit_m_s3 * dt_s)
        self._output = [
            self._output[index] + delta[index] for index in range(2)
        ]
        self._elapsed_s += dt_s
        saturated = innovation_saturated or output_saturated or rate_limited
        return HgdoOutput(
            tuple(self._output),
            ramp * (0.5 if saturated else 1.0),
            ramp >= 1.0,
            saturated,
        )
