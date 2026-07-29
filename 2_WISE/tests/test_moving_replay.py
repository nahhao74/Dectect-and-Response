import pytest

from wise.moving_replay import MovingCalibration, MovingCalibrationConfig


def test_moving_baseline_updates_only_without_wind():
    calibration = MovingCalibration(MovingCalibrationConfig(output_gain=2.0))

    calm = calibration.update((1.0, -1.0), True)
    frozen = calibration.update((2.0, -2.0), False)

    assert abs(calm[0]) < 2.0
    assert frozen == pytest.approx((4.0 - calibration.baseline[0] * 2.0,
                                    -4.0 - calibration.baseline[1] * 2.0))


def test_moving_baseline_does_not_absorb_false_clear_wind():
    calibration = MovingCalibration(MovingCalibrationConfig(
        dt_s=0.1,
        baseline_tau_s=0.1,
        baseline_warmup_s=0.2,
        baseline_residual_gate_m_s2=0.2,
    ))
    calibration.update((0.0, 0.0), True)
    calibration.update((0.0, 0.0), True)

    estimate = calibration.update((1.0, 0.0), True)

    assert estimate == pytest.approx((1.0, 0.0))
    assert calibration.baseline == pytest.approx((0.0, 0.0))
