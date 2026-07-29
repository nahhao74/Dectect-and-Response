from pathlib import Path

from aura import (
    AuraInput,
    FlightModeXY,
    ModeManager,
    ModeManagerConfig,
    load_mode_manager_config,
)


def _sample(vx: float, *, valid: bool = True, new: bool = True) -> AuraInput:
    return AuraInput(
        timestamp_us=1,
        sample_is_new=new,
        command_valid=valid,
        vx_ref_body_flu_m_s=vx,
        vy_ref_body_flu_m_s=0.0,
        vx_meas_body_flu_m_s=0.0,
        vy_meas_body_flu_m_s=0.0,
        roll_rad=0.0,
        pitch_rad=0.0,
        yaw_rad=0.0,
        thrust=0.5,
    )


def test_mode_manager_uses_command_hysteresis_and_freezes_on_invalid_input():
    manager = ModeManager(ModeManagerConfig(0.2, 0.3, 2, 3))

    assert manager.update(_sample(0.4)) is FlightModeXY.HOVER
    assert manager.update(_sample(0.4, valid=False)) is FlightModeXY.HOVER
    assert manager.update(_sample(float("nan"))) is FlightModeXY.HOVER
    assert manager.update(_sample(0.4)) is FlightModeXY.HOVER
    assert manager.update(_sample(0.4)) is FlightModeXY.MOVING
    assert manager.update(_sample(0.0, valid=False)) is FlightModeXY.MOVING
    assert manager.update(_sample(0.0, new=False)) is FlightModeXY.MOVING
    assert manager.update(_sample(0.0)) is FlightModeXY.MOVING
    assert manager.update(_sample(0.0)) is FlightModeXY.MOVING
    assert manager.update(_sample(0.0)) is FlightModeXY.HOVER


def test_mode_manager_loads_calibratable_thresholds_from_yaml():
    root = Path(__file__).resolve().parents[1]

    config = load_mode_manager_config(root / "config" / "model.yaml")

    assert config == ModeManagerConfig(0.2, 0.3, 2, 3)


def test_mode_manager_applies_control_mode_hint_with_same_hysteresis():
    manager = ModeManager(ModeManagerConfig(0.2, 0.3, 2, 3))

    assert manager.update_mode_hint(FlightModeXY.MOVING) is FlightModeXY.HOVER
    assert manager.update_mode_hint(FlightModeXY.MOVING) is FlightModeXY.MOVING
    assert manager.update_mode_hint(FlightModeXY.HOVER) is FlightModeXY.MOVING
    assert manager.update_mode_hint(FlightModeXY.HOVER) is FlightModeXY.MOVING
    assert manager.update_mode_hint(FlightModeXY.HOVER) is FlightModeXY.HOVER
