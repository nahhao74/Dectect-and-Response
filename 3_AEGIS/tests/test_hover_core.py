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


def test_moving_gain_blends_then_rearms_only_after_clear_dwell():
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

    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.45)
    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.3)
    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.3)

    clear = replace(sample, wind_active=False)
    engine.update(clear)
    engine.update(clear)
    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.3)

    engine.update(clear)
    engine.update(clear)
    engine.update(clear)
    assert engine.update(sample).raw_compensation_ned_m_s2[0] == pytest.approx(-0.45)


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


def test_backup_disabled_uses_validated_preferred_without_uio_gating():
    sample = _input()
    sample = replace(
        sample,
        uio=replace(sample.uio, disturbance_ned_m_s2=(-1.0, 0.0)),
    )
    engine = AegisEngine(AegisConfig(
        allow_backup=False,
        confidence_rise_per_s=100.0,
        acceleration_rate_limit_m_s3=1000.0,
    ))

    output = engine.update(sample)

    assert output.selected_observer == "HGDO"
    assert output.effective_confidence == 1.0
    assert output.raw_compensation_ned_m_s2 == pytest.approx((-0.3, 0.0))


def test_moving_integral_accumulates_and_resets_when_wind_clears():
    observer = replace(
        _input().hgdo,
        disturbance_ned_m_s2=(0.0, 0.0),
    )
    sample = replace(
        _input(),
        mode="MOVING",
        hgdo=observer,
        uio=observer,
        velocity_error_ned_m_s=(0.2, 0.0),
    )
    engine = AegisEngine(AegisConfig(
        mode="MOVING",
        allow_backup=False,
        moving_velocity_feedback_gain_s_inv=0.0,
        moving_velocity_integral_gain_s2_inv=1.0,
        confidence_rise_per_s=100.0,
        acceleration_rate_limit_m_s3=1000.0,
    ))

    first = engine.update(sample)
    second = engine.update(sample)
    cleared = engine.update(replace(sample, wind_active=False))

    assert second.velocity_feedback_ned_m_s2[0] > (
        first.velocity_feedback_ned_m_s2[0]
    )
    assert second.velocity_error_integral_ned_m[0] == pytest.approx(0.004)
    assert cleared.velocity_error_integral_ned_m == (0.0, 0.0)


def test_moving_integral_is_bounded_during_output_limiting():
    observer = replace(_input().hgdo, disturbance_ned_m_s2=(0.0, 0.0))
    sample = replace(
        _input(),
        mode="MOVING",
        hgdo=observer,
        uio=observer,
        velocity_error_ned_m_s=(1.0, 0.0),
    )
    engine = AegisEngine(AegisConfig(
        mode="MOVING",
        allow_backup=False,
        moving_velocity_feedback_gain_s_inv=0.0,
        moving_velocity_integral_gain_s2_inv=1.0,
        moving_velocity_integral_limit_m=0.02,
        confidence_rise_per_s=100.0,
        acceleration_rate_limit_m_s3=0.1,
    ))

    for _ in range(10):
        output = engine.update(sample)

    assert output.saturated
    assert output.velocity_error_integral_ned_m == pytest.approx((0.02, 0.0))


def test_moving_integral_freezes_when_hard_limit_pushes_same_direction():
    observer = replace(_input().hgdo, disturbance_ned_m_s2=(0.0, 0.0))
    sample = replace(
        _input(),
        mode="MOVING",
        hgdo=observer,
        uio=observer,
        velocity_error_ned_m_s=(1.0, 0.0),
    )
    engine = AegisEngine(AegisConfig(
        mode="MOVING",
        allow_backup=False,
        moving_velocity_feedback_gain_s_inv=0.0,
        moving_velocity_integral_gain_s2_inv=1.0,
        acceleration_axis_limit_m_s2=0.005,
        acceleration_norm_limit_m_s2=0.005,
        acceleration_rate_limit_m_s3=1000.0,
        confidence_rise_per_s=100.0,
    ))

    first = engine.update(sample)
    second = engine.update(sample)

    assert first.saturated
    assert first.velocity_error_integral_ned_m == pytest.approx((0.01, 0.0))
    assert second.velocity_error_integral_ned_m == pytest.approx((0.01, 0.0))


def test_moving_derivative_is_filtered_and_suppressed_during_reference_change():
    observer = replace(_input().hgdo, disturbance_ned_m_s2=(0.0, 0.0))
    sample = replace(
        _input(),
        mode="MOVING",
        hgdo=observer,
        uio=observer,
        velocity_error_ned_m_s=(0.0, 0.0),
    )
    engine = AegisEngine(AegisConfig(
        mode="MOVING",
        allow_backup=False,
        moving_velocity_feedback_gain_s_inv=0.0,
        moving_velocity_integral_gain_s2_inv=0.0,
        moving_velocity_derivative_gain=0.1,
        moving_velocity_derivative_filter_tau_s=0.01,
        acceleration_axis_limit_m_s2=100.0,
        acceleration_norm_limit_m_s2=100.0,
        acceleration_rate_limit_m_s3=10000.0,
        confidence_rise_per_s=100.0,
    ))

    initial = engine.update(sample)
    rising = engine.update(replace(
        sample, velocity_error_ned_m_s=(0.1, 0.0),
    ))
    transition = engine.update(replace(
        sample,
        velocity_error_ned_m_s=(0.2, 0.0),
        reference_transition=True,
    ))

    assert initial.velocity_derivative_ned_m_s2 == (0.0, 0.0)
    assert rising.velocity_error_rate_ned_m_s2[0] == pytest.approx(5.0)
    assert rising.velocity_derivative_ned_m_s2[0] == pytest.approx(0.5)
    assert transition.velocity_derivative_ned_m_s2 == (0.0, 0.0)


def test_invalid_velocity_error_resets_pid_state():
    observer = replace(_input().hgdo, disturbance_ned_m_s2=(0.0, 0.0))
    sample = replace(
        _input(),
        mode="MOVING",
        hgdo=observer,
        uio=observer,
        velocity_error_ned_m_s=(0.2, 0.0),
    )
    engine = AegisEngine(AegisConfig(
        mode="MOVING",
        allow_backup=False,
        moving_velocity_integral_gain_s2_inv=1.0,
        moving_velocity_derivative_gain=0.1,
        confidence_rise_per_s=100.0,
        acceleration_rate_limit_m_s3=1000.0,
    ))

    engine.update(sample)
    output = engine.update(replace(sample, velocity_error_valid=False))

    assert output.velocity_feedback_ned_m_s2 == (0.0, 0.0)
    assert output.velocity_error_integral_ned_m == (0.0, 0.0)
    assert output.velocity_error_rate_ned_m_s2 == (0.0, 0.0)


def test_compensation_fall_rate_still_uses_output_filter():
    engine = AegisEngine(AegisConfig(
        hover_gain=1.0,
        confidence_rise_per_s=100.0,
        confidence_fall_per_s=100.0,
        acceleration_rate_limit_m_s3=1.0,
        acceleration_fall_rate_limit_m_s3=10.0,
        filter_alpha=0.6,
        dt_s=0.1,
    ))

    for _ in range(5):
        active = engine.update(_input())
    weaker_observer = replace(
        _input().hgdo,
        disturbance_ned_m_s2=(0.1, 0.0),
    )
    weaker_wind = replace(
        _input(),
        hgdo=weaker_observer,
        uio=weaker_observer,
    )
    still_active = engine.update(weaker_wind)
    cleared = engine.update(replace(weaker_wind, wind_active=False))

    assert active.limited_compensation_ned_m_s2 == pytest.approx((-0.3, 0.0))
    assert still_active.limited_compensation_ned_m_s2 == pytest.approx((-0.24, 0.0))
    assert cleared.limited_compensation_ned_m_s2 == pytest.approx((-0.096, 0.0))
