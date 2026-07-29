from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


Vector2 = tuple[float, float]
DEFAULT_HOVER_GAIN = 0.3
DEFAULT_MOVING_GAIN = 0.3
DEFAULT_MOVING_FAST_GAIN = 0.6


class FallbackState(str, Enum):
    NORMAL = "NORMAL"
    DEGRADED = "DEGRADED"
    RAMP_TO_ZERO = "RAMP_TO_ZERO"
    PX4_NOMINAL_ONLY = "PX4_NOMINAL_ONLY"


@dataclass(frozen=True, slots=True)
class ObserverSample:
    timestamp_s: float
    disturbance_ned_m_s2: Vector2
    quality: float
    valid: bool


@dataclass(frozen=True, slots=True)
class AegisInput:
    timestamp_s: float
    mode: str
    wind_active: bool
    aura_confidence: float
    aura_data_quality: float
    aura_valid: bool
    hgdo: ObserverSample
    uio: ObserverSample
    estimator_valid: bool
    offboard_valid: bool
    armed: bool
    landed: bool
    actuator_saturated: bool = False
    tilt_saturated: bool = False
    thrust_saturated: bool = False
    velocity_error_ned_m_s: Vector2 = (0.0, 0.0)


@dataclass(frozen=True, slots=True)
class AegisConfig:
    mode: str = "HOVER"
    preferred_observer: str = "HGDO"
    allow_backup: bool = True
    hover_gain: float = DEFAULT_HOVER_GAIN
    moving_gain: float = DEFAULT_MOVING_GAIN
    moving_fast_gain: float = DEFAULT_MOVING_FAST_GAIN
    moving_fast_duration_s: float = 2.2
    moving_rearm_clear_s: float = 1.0
    moving_binary_confidence: bool = False
    moving_confidence_exponent: float = 1.0
    moving_velocity_feedback_gain_s_inv: float = 0.0
    observer_quality_min: float = 0.5
    single_observer_agreement: float = 0.7
    disagreement_limit_m_s2: float = 0.5
    observer_norm_limit_m_s2: float = 5.0
    stale_limit_s: float = 0.03
    confidence_rise_per_s: float = 2.0
    confidence_fall_per_s: float = 10.0
    acceleration_axis_limit_m_s2: float = 1.5
    acceleration_norm_limit_m_s2: float = 2.0
    acceleration_rate_limit_m_s3: float = 5.0
    filter_alpha: float = 1.0
    dt_s: float = 0.01

    def __post_init__(self) -> None:
        if self.mode not in {"HOVER", "MOVING"}:
            raise ValueError("mode must be HOVER or MOVING")
        if self.preferred_observer not in {"HGDO", "UIO", "NONE"}:
            raise ValueError("preferred_observer must be HGDO, UIO, or NONE")
        positive = (
            self.hover_gain,
            self.moving_gain,
            self.moving_fast_gain,
            self.moving_fast_duration_s,
            self.moving_rearm_clear_s,
            self.moving_confidence_exponent,
            self.disagreement_limit_m_s2,
            self.observer_norm_limit_m_s2,
            self.stale_limit_s,
            self.confidence_rise_per_s,
            self.confidence_fall_per_s,
            self.acceleration_axis_limit_m_s2,
            self.acceleration_norm_limit_m_s2,
            self.acceleration_rate_limit_m_s3,
            self.dt_s,
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in positive):
            raise ValueError("AEGIS limits, gains, rates, and dt must be positive")
        if self.moving_confidence_exponent > 1.0:
            raise ValueError("moving confidence exponent must be in (0, 1]")
        if (
            not math.isfinite(self.moving_velocity_feedback_gain_s_inv)
            or self.moving_velocity_feedback_gain_s_inv < 0.0
        ):
            raise ValueError("moving velocity feedback gain must be non-negative")
        bounded = (
            self.observer_quality_min,
            self.single_observer_agreement,
            self.filter_alpha,
        )
        if any(not 0.0 <= value <= 1.0 for value in bounded):
            raise ValueError("AEGIS quality and filter values must be in [0, 1]")


@dataclass(frozen=True, slots=True)
class AegisOutput:
    timestamp_s: float
    selected_observer: str
    selected_disturbance_ned_m_s2: Vector2
    effective_confidence: float
    raw_compensation_ned_m_s2: Vector2
    limited_compensation_ned_m_s2: Vector2
    fallback_state: FallbackState
    saturated: bool
    valid: bool


def _finite_vector(value: Vector2) -> bool:
    return all(math.isfinite(component) for component in value)


def _norm(value: Vector2) -> float:
    return math.hypot(*value)


def _scale_to_norm(value: Vector2, limit: float) -> Vector2:
    magnitude = _norm(value)
    if magnitude <= limit:
        return value
    scale = limit / magnitude
    return value[0] * scale, value[1] * scale


def _move_towards(current: Vector2, target: Vector2, maximum_step: float) -> Vector2:
    delta = target[0] - current[0], target[1] - current[1]
    limited = _scale_to_norm(delta, maximum_step)
    return current[0] + limited[0], current[1] + limited[1]


class AegisEngine:
    """Stateful 100 Hz compensation core; it does not publish to PX4."""

    def __init__(self, config: AegisConfig) -> None:
        self.config = config
        self._confidence = 0.0
        self._compensation: Vector2 = (0.0, 0.0)
        self._moving_active_s = 0.0
        self._moving_clear_s = config.moving_rearm_clear_s

    def _gain(self, wind_active: bool) -> float:
        if self.config.mode == "HOVER":
            return self.config.hover_gain
        if wind_active:
            if self._moving_clear_s >= self.config.moving_rearm_clear_s:
                self._moving_active_s = 0.0
            self._moving_clear_s = 0.0
            self._moving_active_s += self.config.dt_s
        else:
            self._moving_clear_s += self.config.dt_s
        return (
            self.config.moving_fast_gain
            if self._moving_active_s <= self.config.moving_fast_duration_s
            else self.config.moving_gain
        )

    def _observer_valid(self, sample: ObserverSample, now_s: float) -> bool:
        age = now_s - sample.timestamp_s
        return (
            sample.valid
            and 0.0 <= age <= self.config.stale_limit_s
            and sample.quality >= self.config.observer_quality_min
            and _finite_vector(sample.disturbance_ned_m_s2)
            and _norm(sample.disturbance_ned_m_s2)
            <= self.config.observer_norm_limit_m_s2
        )

    def _select(
        self,
        sample: AegisInput,
    ) -> tuple[str, ObserverSample | None, float]:
        observers = {"HGDO": sample.hgdo, "UIO": sample.uio}
        valid = {
            name: self._observer_valid(observer, sample.timestamp_s)
            for name, observer in observers.items()
        }
        preferred = self.config.preferred_observer
        if preferred == "NONE":
            return "NONE", None, 0.0
        selected = preferred
        if not valid[preferred]:
            backup = "UIO" if preferred == "HGDO" else "HGDO"
            if not self.config.allow_backup or not valid[backup]:
                return "NONE", None, 0.0
            selected = backup
        if valid["HGDO"] and valid["UIO"]:
            disagreement = _norm(
                (
                    sample.hgdo.disturbance_ned_m_s2[0]
                    - sample.uio.disturbance_ned_m_s2[0],
                    sample.hgdo.disturbance_ned_m_s2[1]
                    - sample.uio.disturbance_ned_m_s2[1],
                )
            )
            agreement = max(
                0.0,
                1.0 - disagreement / self.config.disagreement_limit_m_s2,
            )
        else:
            agreement = self.config.single_observer_agreement
        return selected, observers[selected], agreement

    def _confidence_target(
        self,
        sample: AegisInput,
        observer: ObserverSample | None,
        agreement: float,
    ) -> float:
        healthy = (
            sample.mode == self.config.mode
            and sample.wind_active
            and sample.aura_valid
            and sample.estimator_valid
            and sample.offboard_valid
            and sample.armed
            and not sample.landed
            and not sample.actuator_saturated
            and not sample.tilt_saturated
            and not sample.thrust_saturated
            and observer is not None
        )
        if not healthy:
            return 0.0
        aura_confidence = max(0.0, min(1.0, sample.aura_confidence))
        if self.config.mode == "MOVING":
            aura_confidence = (
                1.0
                if self.config.moving_binary_confidence
                else aura_confidence ** self.config.moving_confidence_exponent
            )
        return max(
            0.0,
            min(
                1.0,
                aura_confidence
                * sample.aura_data_quality
                * observer.quality
                * agreement,
            ),
        )

    def _limit(self, target: Vector2) -> tuple[Vector2, bool]:
        axis = tuple(
            max(
                -self.config.acceleration_axis_limit_m_s2,
                min(self.config.acceleration_axis_limit_m_s2, value),
            )
            for value in target
        )
        norm_limited = _scale_to_norm(
            (axis[0], axis[1]),
            self.config.acceleration_norm_limit_m_s2,
        )
        rate_limited = _move_towards(
            self._compensation,
            norm_limited,
            self.config.acceleration_rate_limit_m_s3 * self.config.dt_s,
        )
        alpha = self.config.filter_alpha
        filtered = (
            alpha * rate_limited[0] + (1.0 - alpha) * self._compensation[0],
            alpha * rate_limited[1] + (1.0 - alpha) * self._compensation[1],
        )
        if not _finite_vector(filtered):
            return (0.0, 0.0), True
        saturated = any(
            abs(a - b) > 1e-12 for a, b in zip(target, filtered)
        )
        return filtered, saturated

    def update(self, sample: AegisInput) -> AegisOutput:
        selected, observer, agreement = self._select(sample)
        target_confidence = self._confidence_target(sample, observer, agreement)
        confidence_step = (
            self.config.confidence_rise_per_s
            if target_confidence > self._confidence
            else self.config.confidence_fall_per_s
        ) * self.config.dt_s
        self._confidence += max(
            -confidence_step,
            min(confidence_step, target_confidence - self._confidence),
        )
        disturbance = (
            observer.disturbance_ned_m_s2
            if observer is not None else (0.0, 0.0)
        )
        gain = self._gain(sample.wind_active)
        feedback = (
            tuple(
                self.config.moving_velocity_feedback_gain_s_inv * value
                for value in sample.velocity_error_ned_m_s
            )
            if self.config.mode == "MOVING"
            and target_confidence > 0.0
            and _finite_vector(sample.velocity_error_ned_m_s)
            else (0.0, 0.0)
        )
        raw = tuple(
            -self._confidence * gain * value + feedback[index]
            for index, value in enumerate(disturbance)
        )
        limited, saturated = self._limit(raw)
        self._compensation = limited
        valid = observer is not None and target_confidence > 0.0
        if valid:
            fallback = (
                FallbackState.NORMAL
                if selected == self.config.preferred_observer
                else FallbackState.DEGRADED
            )
        elif _norm(limited) > 1e-9:
            fallback = FallbackState.RAMP_TO_ZERO
        else:
            fallback = FallbackState.PX4_NOMINAL_ONLY
        return AegisOutput(
            timestamp_s=sample.timestamp_s,
            selected_observer=selected,
            selected_disturbance_ned_m_s2=disturbance,
            effective_confidence=self._confidence,
            raw_compensation_ned_m_s2=raw,
            limited_compensation_ned_m_s2=limited,
            fallback_state=fallback,
            saturated=saturated,
            valid=valid,
        )
