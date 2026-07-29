import math
from dataclasses import replace

import pytest

from aegis.core import (
    AegisConfig,
    AegisEngine,
    AegisInput,
    FallbackState,
    ObserverSample,
)


def _input(direction_rad: float = 0.0) -> AegisInput:
    estimate = ObserverSample(
        timestamp_s=1.0,
        disturbance_ned_m_s2=(
            math.cos(direction_rad),
            math.sin(direction_rad),
        ),
        quality=1.0,
        valid=True,
    )
    return AegisInput(
        timestamp_s=1.0,
        mode="HOVER",
        wind_active=True,
        aura_confidence=1.0,
        aura_data_quality=1.0,
        aura_valid=True,
        hgdo=estimate,
        uio=estimate,
        estimator_valid=True,
        offboard_valid=True,
        armed=True,
        landed=False,
    )


def test_validated_hover_gain_is_the_runtime_default():
    assert AegisConfig().hover_gain == 0.3


def test_moving_uses_uio_and_opposes_disturbance_without_changing_hover():
    sample = replace(_input(), mode="MOVING")
    engine = AegisEngine(AegisConfig(
        mode="MOVING",
        preferred_observer="UIO",
        moving_gain=0.3,
        moving_fast_gain=0.3,
        confidence_rise_per_s=100.0,
        acceleration_rate_limit_m_s3=1000.0,
    ))

    output = engine.update(sample)

    assert output.selected_observer == "UIO"
    assert output.raw_compensation_ned_m_s2 == pytest.approx((-0.3, 0.0))
    assert AegisConfig().preferred_observer == "HGDO"


def test_moving_boosts_once_then_rearms_only_after_clear_dwell():
    sample = replace(_input(), mode="MOVING")
    engine = AegisEngine(AegisConfig(
        mode="MOVING",
        preferred_observer="UIO",
        moving_gain=0.3,
        moving_fast_gain=0.6,
        moving_fast_duration_s=0.02,
        moving_rearm_clear_s=0.03,
        confidence_rise_per_s=100.0,
        confidence_fall_per_s=100.0,
        acceleration_rate_limit_m_s3=1000.0,
    ))

    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.6)
    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.6)
    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.3)

    clear = replace(sample, wind_active=False)
    engine.update(clear)
    engine.update(clear)
    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.3)

    engine.update(clear)
    engine.update(clear)
    engine.update(clear)
    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.6)


def test_moving_binary_confidence_does_not_change_hover():
    low_confidence = replace(_input(), aura_confidence=0.05)
    moving = replace(low_confidence, mode="MOVING")
    common = dict(
        moving_binary_confidence=True,
        confidence_rise_per_s=100.0,
        acceleration_rate_limit_m_s3=1000.0,
    )

    hover_output = AegisEngine(AegisConfig(**common)).update(low_confidence)
    moving_output = AegisEngine(AegisConfig(
        mode="MOVING", preferred_observer="UIO", moving_gain=0.3,
        moving_fast_gain=0.3, **common,
    )).update(moving)

    assert moving_output.raw_compensation_ned_m_s2[0] == pytest.approx(-0.3)
    assert hover_output.raw_compensation_ned_m_s2[0] == pytest.approx(-0.015)


def test_moving_confidence_exponent_boosts_softly_without_changing_hover():
    low_confidence = replace(_input(), aura_confidence=0.04)
    common = dict(
        moving_confidence_exponent=0.5,
        confidence_rise_per_s=100.0,
        acceleration_rate_limit_m_s3=1000.0,
    )
    hover = AegisEngine(AegisConfig(**common)).update(low_confidence)
    moving = AegisEngine(AegisConfig(
        mode="MOVING",
        preferred_observer="UIO",
        moving_gain=0.3,
        moving_fast_gain=0.3,
        **common,
    )).update(replace(low_confidence, mode="MOVING"))

    assert hover.raw_compensation_ned_m_s2[0] == pytest.approx(-0.012)
    assert moving.raw_compensation_ned_m_s2[0] == pytest.approx(-0.06)


def test_moving_velocity_feedback_damps_error_without_changing_hover():
    sample = replace(
        _input(),
        velocity_error_ned_m_s=(0.2, -0.1),
    )
    common = dict(
        moving_velocity_feedback_gain_s_inv=0.5,
        confidence_rise_per_s=100.0,
        acceleration_rate_limit_m_s3=1000.0,
    )
    hover = AegisEngine(AegisConfig(**common)).update(sample)
    moving = AegisEngine(AegisConfig(
        mode="MOVING",
        preferred_observer="UIO",
        moving_gain=0.3,
        moving_fast_gain=0.3,
        **common,
    )).update(replace(sample, mode="MOVING"))

    assert hover.raw_compensation_ned_m_s2 == pytest.approx((-0.3, 0.0))
    assert moving.raw_compensation_ned_m_s2 == pytest.approx((-0.2, -0.05))


@pytest.mark.parametrize("direction", [index * math.pi / 4.0 for index in range(8)])
def test_hover_compensation_has_opposite_sign_in_eight_directions(direction):
    engine = AegisEngine(
        AegisConfig(
            confidence_rise_per_s=100.0,
            acceleration_rate_limit_m_s3=1000.0,
        )
    )

    output = engine.update(_input(direction))

    disturbance = output.selected_disturbance_ned_m_s2
    compensation = output.limited_compensation_ned_m_s2
    assert disturbance[0] * compensation[0] + disturbance[1] * compensation[1] < 0.0
    assert output.fallback_state is FallbackState.NORMAL


def test_stale_observer_ramps_to_px4_nominal_without_holding_last_estimate():
    config = AegisConfig(
        confidence_rise_per_s=100.0,
        confidence_fall_per_s=100.0,
        acceleration_rate_limit_m_s3=5.0,
    )
    engine = AegisEngine(config)
    for _ in range(5):
        active = engine.update(_input())
    stale_observer = replace(_input().hgdo, timestamp_s=0.0)
    stale = replace(_input(), timestamp_s=1.1, hgdo=stale_observer, uio=stale_observer)

    ramping = engine.update(stale)

    assert active.valid
    assert not ramping.valid
    assert ramping.selected_observer == "NONE"
    assert ramping.fallback_state is FallbackState.RAMP_TO_ZERO
    assert abs(ramping.limited_compensation_ned_m_s2[0]) < abs(
        active.limited_compensation_ned_m_s2[0]
    )


def test_safety_limits_axis_norm_and_rate():
    engine = AegisEngine(
        AegisConfig(
            hover_gain=10.0,
            confidence_rise_per_s=100.0,
            acceleration_axis_limit_m_s2=0.4,
            acceleration_norm_limit_m_s2=0.5,
            acceleration_rate_limit_m_s3=2.0,
        )
    )

    output = engine.update(_input(math.pi / 4.0))

    assert math.hypot(*output.limited_compensation_ned_m_s2) == pytest.approx(0.02)
    assert output.saturated


def test_invalid_preferred_observer_uses_valid_backup_as_degraded():
    sample = _input()
    sample = replace(sample, hgdo=replace(sample.hgdo, valid=False))
    engine = AegisEngine(
        AegisConfig(
            confidence_rise_per_s=100.0,
            acceleration_rate_limit_m_s3=1000.0,
        )
    )

    output = engine.update(sample)

    assert output.selected_observer == "UIO"
    assert output.fallback_state is FallbackState.DEGRADED
