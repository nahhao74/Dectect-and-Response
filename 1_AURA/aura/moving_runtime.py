from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np


Vector2 = tuple[float, float]


@dataclass(frozen=True, slots=True)
class MovingRuntimeConfig:
    fast_threshold: float
    clear_dwell_s: float
    imu_mean: Vector2
    imu_cholesky: tuple[Vector2, Vector2]
    warmup_s: float = 1.0
    transition_scale: float = 2.0


@dataclass(frozen=True, slots=True)
class MovingDetection:
    timestamp_s: float
    wind_active: bool
    confidence: float
    fast_score: float
    confirmed_score: float
    valid: bool


def load_moving_runtime_config(artifacts_dir: Path) -> MovingRuntimeConfig:
    replay = json.loads(
        (
            artifacts_dir
            / "reports/detector_moving_two_rate_replay_report.json"
        ).read_text(encoding="utf-8")
    )["modes"]["MOVING"]["two_rate_replay"]
    if not replay.get("pass"):
        raise ValueError("frozen MOVING detector is not PASS")
    selected = replay["selected"]["config"]
    imu = replay["imu_change_whitener"]
    if selected.get("confirmation") != "2_of_3":
        raise ValueError("MOVING runtime requires frozen 2-of-3 confirmation")
    transition_scale = float(selected["transition_scale"])
    if not math.isfinite(transition_scale) or transition_scale < 1.0:
        raise ValueError("MOVING transition scale must be finite and >= 1")
    return MovingRuntimeConfig(
        fast_threshold=float(selected["fast_threshold"]),
        clear_dwell_s=float(selected["clear_dwell_s"]),
        imu_mean=tuple(float(value) for value in imu["mean"]),
        imu_cholesky=tuple(
            tuple(float(value) for value in row)
            for row in imu["cholesky"]
        ),
        transition_scale=transition_scale,
    )


class ReferenceTransitionGate:
    def __init__(self, filter_tau_s: float = 0.15) -> None:
        self.filter_tau_s = filter_tau_s
        self.reset()

    def reset(self) -> None:
        self._last_time_s: float | None = None
        self._last_velocity: np.ndarray | None = None
        self._acceleration = np.zeros(2)
        self._last_change_s = math.inf

    def update(self, timestamp_s: float, velocity_xy: Vector2) -> None:
        velocity = np.asarray(velocity_xy, dtype=float)
        if not math.isfinite(timestamp_s) or not np.isfinite(velocity).all():
            self.reset()
            return
        if self._last_time_s is None:
            self._last_time_s = timestamp_s
            self._last_velocity = velocity
            self._last_change_s = timestamp_s
            return
        dt = timestamp_s - self._last_time_s
        if not 0.0 < dt <= 0.20:
            self.reset()
            self.update(timestamp_s, velocity_xy)
            return
        assert self._last_velocity is not None
        delta = velocity - self._last_velocity
        alpha = math.exp(-dt / max(self.filter_tau_s, 1e-3))
        raw_acceleration = delta / dt
        self._acceleration = (
            alpha * self._acceleration + (1.0 - alpha) * raw_acceleration
        )
        # Match the collector's 0.02 change at its 100 Hz control rate.
        if float(np.linalg.norm(delta)) >= 2.0 * dt:
            self._last_change_s = timestamp_s
        self._last_time_s = timestamp_s
        self._last_velocity = velocity

    def active(self, timestamp_s: float) -> bool:
        return bool(
            self._last_time_s is None
            or timestamp_s - self._last_time_s > 0.10
            or float(np.linalg.norm(self._acceleration)) >= 0.15
            or timestamp_s - self._last_change_s <= 0.50
        )


class MovingFastDetector:
    def __init__(self, config: MovingRuntimeConfig) -> None:
        self.config = config
        self._imu_mean = np.asarray(config.imu_mean)
        self._imu_cholesky = np.asarray(config.imu_cholesky)
        self.reset()

    def reset(self) -> None:
        self._started_s: float | None = None
        self._last_imu_s: float | None = None
        self._last_acceleration: np.ndarray | None = None
        self._scores: list[float] = []
        self._wind_active = False
        self._last_evidence_s = -math.inf
        self._fast_score = 0.0
        self._confirmed_score = 0.0

    def update(
        self,
        timestamp_s: float,
        acceleration_xy: Vector2,
        *,
        reference_transition: bool,
    ) -> MovingDetection:
        acceleration = np.asarray(acceleration_xy, dtype=float)
        if not math.isfinite(timestamp_s) or not np.isfinite(acceleration).all():
            self.reset()
            return self.output(timestamp_s, False)
        if self._started_s is None:
            self._started_s = timestamp_s
        if self._last_imu_s is not None:
            dt = timestamp_s - self._last_imu_s
            if not 0.0 < dt <= 0.02:
                self._last_acceleration = None
                self._scores.clear()
        change = (
            np.zeros(2)
            if self._last_acceleration is None
            else acceleration - self._last_acceleration
        )
        whitened = np.linalg.solve(
            self._imu_cholesky,
            change - self._imu_mean,
        )
        self._fast_score = float(whitened @ whitened)
        self._scores.append(
            self._fast_score / self.config.transition_scale
            if reference_transition else self._fast_score
        )
        self._scores = self._scores[-3:]
        self._confirmed_score = (
            sorted(self._scores, reverse=True)[1]
            if len(self._scores) >= 2 else -math.inf
        )
        warmed = timestamp_s - self._started_s >= self.config.warmup_s
        if warmed and self._confirmed_score >= self.config.fast_threshold:
            self._wind_active = True
            self._last_evidence_s = timestamp_s
        elif (
            self._wind_active
            and timestamp_s - self._last_evidence_s >= self.config.clear_dwell_s
        ):
            self._wind_active = False
        self._last_imu_s = timestamp_s
        self._last_acceleration = acceleration
        return self.output(timestamp_s, warmed)

    def output(self, timestamp_s: float, valid: bool) -> MovingDetection:
        ratio = self._confirmed_score / self.config.fast_threshold
        return MovingDetection(
            timestamp_s=timestamp_s,
            wind_active=self._wind_active,
            confidence=min(1.0, max(0.0, ratio)) if self._wind_active else 0.0,
            fast_score=self._fast_score,
            confirmed_score=self._confirmed_score,
            valid=valid,
        )
