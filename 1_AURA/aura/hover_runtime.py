from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np


Vector2 = tuple[float, float]


@dataclass(frozen=True, slots=True)
class HoverRuntimeConfig:
    fast_threshold: float
    persistent_decay: float
    persistent_kappa: float
    persistent_clip: float
    persistent_threshold: float
    clear_dwell_s: float
    imu_mean: Vector2
    imu_cholesky: tuple[Vector2, Vector2]
    persistent_mean: Vector2
    persistent_cholesky: tuple[Vector2, Vector2]
    warmup_s: float = 1.0


@dataclass(frozen=True, slots=True)
class HoverDetection:
    timestamp_s: float
    wind_active: bool
    persistent_active: bool
    confidence: float
    fast_score: float
    persistent_score: float
    valid: bool


def load_hover_runtime_config(artifacts_dir: Path) -> HoverRuntimeConfig:
    reports = artifacts_dir / "reports"
    replay = json.loads(
        (reports / "detector_hover_two_rate_replay_report.json").read_text(
            encoding="utf-8",
        )
    )["modes"]["HOVER"]["two_rate_replay"]
    if not replay.get("pass"):
        raise ValueError("frozen HOVER two-rate detector is not PASS")
    shadow = json.loads(
        (reports / "detector_hover_gazebo_shadow_report.json").read_text(
            encoding="utf-8",
        )
    )
    if not shadow.get("pass"):
        raise ValueError("HOVER Gazebo shadow detector is not PASS")
    values = replay["selected"]["config"]
    imu = replay["imu_change_whitener"]
    persistent = shadow["persistent_whitener"]
    return HoverRuntimeConfig(
        fast_threshold=float(values["fast_threshold"]),
        persistent_decay=float(values["persistent_decay"]),
        persistent_kappa=float(values["persistent_kappa"]),
        persistent_clip=float(values["persistent_clip"]),
        persistent_threshold=float(values["persistent_threshold"]),
        clear_dwell_s=float(values["clear_dwell_s"]),
        imu_mean=tuple(float(value) for value in imu["mean"]),
        imu_cholesky=tuple(
            tuple(float(value) for value in row)
            for row in imu["cholesky"]
        ),
        persistent_mean=tuple(float(value) for value in persistent["mean"]),
        persistent_cholesky=tuple(
            tuple(float(value) for value in row)
            for row in persistent["cholesky"]
        ),
    )


class HoverTwoRateDetector:
    """Incremental form of the frozen HOVER two-rate replay detector."""

    def __init__(self, config: HoverRuntimeConfig) -> None:
        self.config = config
        self._imu_mean = np.asarray(config.imu_mean)
        self._imu_cholesky = np.asarray(config.imu_cholesky)
        self._persistent_mean = np.asarray(config.persistent_mean)
        self._persistent_cholesky = np.asarray(config.persistent_cholesky)
        self.reset()

    def reset(self) -> None:
        self._started_s: float | None = None
        self._last_imu_s: float | None = None
        self._last_acceleration: np.ndarray | None = None
        self._last_effort_s: float | None = None
        self._effort_baseline: np.ndarray | None = None
        self._persistent_score = 0.0
        self._fast_score = 0.0
        self._wind_active = False
        self._last_evidence_s = -math.inf

    def update_effort(self, timestamp_s: float, effort_xy: Vector2) -> None:
        effort = np.asarray(effort_xy, dtype=float)
        if not math.isfinite(timestamp_s) or not np.isfinite(effort).all():
            self.reset()
            return
        if (
            self._last_effort_s is not None
            and timestamp_s == self._last_effort_s
        ):
            return
        if (
            self._last_effort_s is not None
            and not 0.0 < timestamp_s - self._last_effort_s <= 0.03
        ):
            self.reset()
        if self._started_s is None:
            self._started_s = timestamp_s
            self._effort_baseline = effort.copy()
        assert self._effort_baseline is not None
        if timestamp_s - self._started_s < self.config.warmup_s:
            self._effort_baseline += 0.05 * (effort - self._effort_baseline)
            self._persistent_score = 0.0
        else:
            evidence = np.linalg.solve(
                self._persistent_cholesky,
                effort - self._effort_baseline - self._persistent_mean,
            )
            level = min(float(np.linalg.norm(evidence)), self.config.persistent_clip)
            self._persistent_score = max(
                0.0,
                self.config.persistent_decay * self._persistent_score
                + level
                - self.config.persistent_kappa,
            )
            if (
                self._wind_active
                and self._persistent_score >= self.config.persistent_threshold
            ):
                self._last_evidence_s = timestamp_s
        self._last_effort_s = timestamp_s

    def update_imu(
        self,
        timestamp_s: float,
        acceleration_xy: Vector2,
        *,
        reference_transition: bool = False,
    ) -> HoverDetection:
        acceleration = np.asarray(acceleration_xy, dtype=float)
        valid = math.isfinite(timestamp_s) and np.isfinite(acceleration).all()
        if not valid:
            self.reset()
            return self.output(timestamp_s, False)
        if self._last_imu_s is not None:
            dt = timestamp_s - self._last_imu_s
            if not 0.0 < dt <= 0.02:
                self._last_acceleration = None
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
        warmed = (
            self._started_s is not None
            and timestamp_s - self._started_s >= self.config.warmup_s
        )
        if (
            warmed
            and not reference_transition
            and self._fast_score >= self.config.fast_threshold
        ):
            self._wind_active = True
            self._last_evidence_s = timestamp_s
        elif (
            self._wind_active
            and timestamp_s - self._last_evidence_s
            >= self.config.clear_dwell_s
            and self._persistent_score < self.config.persistent_threshold
        ):
            self._wind_active = False
        self._last_imu_s = timestamp_s
        self._last_acceleration = acceleration
        return self.output(timestamp_s, warmed)

    def output(self, timestamp_s: float, valid: bool) -> HoverDetection:
        evidence_ratio = max(
            self._fast_score / self.config.fast_threshold,
            self._persistent_score / self.config.persistent_threshold,
        )
        confidence = min(1.0, evidence_ratio) if self._wind_active else 0.0
        return HoverDetection(
            timestamp_s=timestamp_s,
            wind_active=self._wind_active,
            persistent_active=(
                self._wind_active
                and self._persistent_score >= self.config.persistent_threshold
            ),
            confidence=confidence,
            fast_score=self._fast_score,
            persistent_score=self._persistent_score,
            valid=valid,
        )
