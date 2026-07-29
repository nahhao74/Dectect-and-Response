from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class FlightModeXY(str, Enum):
    HOVER = "HOVER"
    MOVING = "MOVING"


@dataclass(frozen=True, slots=True)
class AuraInput:
    timestamp_us: int
    sample_is_new: bool
    command_valid: bool
    vx_ref_body_flu_m_s: float
    vy_ref_body_flu_m_s: float
    vx_meas_body_flu_m_s: float
    vy_meas_body_flu_m_s: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float
    thrust: float


@dataclass(frozen=True, slots=True)
class AuraOutput:
    timestamp_us: int
    mode: FlightModeXY
    velocity_predicted_body_flu_m_s: tuple[float, float]
    residual_body_flu_m_s: tuple[float, float]
    residual_whitened: tuple[float, float]
    mahalanobis_score: float
    cusum_score: float
    confidence: float
    data_quality: float
    wind_active: bool
    valid: bool
