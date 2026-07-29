from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import yaml

from .interfaces import AuraInput, FlightModeXY


@dataclass(frozen=True, slots=True)
class ModeManagerConfig:
    hover_max_speed_m_s: float
    moving_min_speed_m_s: float
    enter_samples: int
    exit_samples: int
    startup_mode: FlightModeXY = FlightModeXY.HOVER

    def __post_init__(self) -> None:
        if self.hover_max_speed_m_s < 0:
            raise ValueError("hover_max_speed_m_s must be non-negative")
        if self.moving_min_speed_m_s <= self.hover_max_speed_m_s:
            raise ValueError("moving_min_speed_m_s must exceed hover_max_speed_m_s")
        if self.enter_samples < 1 or self.exit_samples < 1:
            raise ValueError("hysteresis sample counts must be positive")


def load_mode_manager_config(path: Path | str) -> ModeManagerConfig:
    document = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    values = document.get("mode_manager", {})
    try:
        return ModeManagerConfig(
            hover_max_speed_m_s=float(values["hover_max_speed_m_s"]),
            moving_min_speed_m_s=float(values["moving_min_speed_m_s"]),
            enter_samples=int(values["enter_samples"]),
            exit_samples=int(values["exit_samples"]),
            startup_mode=FlightModeXY(values["startup_mode"]),
        )
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"invalid mode_manager configuration: {path}") from exc


class ModeManager:
    """Classify Hover/Moving from the command only, with hysteresis."""

    def __init__(self, config: ModeManagerConfig) -> None:
        self.config = config
        self.mode = config.startup_mode
        self._candidate_samples = 0

    def update_mode_hint(
        self,
        mode: FlightModeXY,
        *,
        sample_is_new: bool = True,
    ) -> FlightModeXY:
        if not sample_is_new:
            return self.mode
        if mode is self.mode:
            self._candidate_samples = 0
            return self.mode
        self._candidate_samples += 1
        required = (
            self.config.enter_samples
            if mode is FlightModeXY.MOVING
            else self.config.exit_samples
        )
        if self._candidate_samples >= required:
            self.mode = mode
            self._candidate_samples = 0
        return self.mode

    def update(self, sample: AuraInput) -> FlightModeXY:
        if not sample.sample_is_new:
            return self.mode
        if not sample.command_valid or not all(math.isfinite(value) for value in (
            sample.vx_ref_body_flu_m_s,
            sample.vy_ref_body_flu_m_s,
        )):
            self._candidate_samples = 0
            return self.mode

        speed = math.hypot(
            sample.vx_ref_body_flu_m_s,
            sample.vy_ref_body_flu_m_s,
        )
        if self.mode is FlightModeXY.HOVER:
            self._candidate_samples = (
                self._candidate_samples + 1
                if speed > self.config.moving_min_speed_m_s else 0
            )
            if self._candidate_samples >= self.config.enter_samples:
                self.mode = FlightModeXY.MOVING
                self._candidate_samples = 0
        else:
            self._candidate_samples = (
                self._candidate_samples + 1
                if speed < self.config.hover_max_speed_m_s else 0
            )
            if self._candidate_samples >= self.config.exit_samples:
                self.mode = FlightModeXY.HOVER
                self._candidate_samples = 0
        return self.mode
