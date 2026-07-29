import math

import pytest

from wise.dynamics import MotorModel, NominalDynamicsProvider, body_frd_to_ned


def test_body_frd_to_ned_and_nominal_acceleration_signs():
    assert body_frd_to_ned((1.0, 0.0, 0.0), 0.0, 0.0, math.pi / 2.0) == (
        pytest.approx(0.0, abs=1e-12),
        pytest.approx(1.0),
        pytest.approx(0.0, abs=1e-12),
    )
    provider = NominalDynamicsProvider()
    level = provider.acceleration_xy_ned((0.726,) * 4, (0.0, 0.0, 0.0), 0.01)
    assert level == pytest.approx((0.0, 0.0), abs=1e-12)
    pitched = provider.acceleration_xy_ned(
        (0.726,) * 4, (0.0, math.radians(10.0), 0.0), 0.01,
    )
    assert pitched[0] < 0.0
    assert abs(pitched[1]) < 1e-12


def test_moving_drag_is_opt_in_and_opposes_velocity():
    hover = NominalDynamicsProvider()
    moving = NominalDynamicsProvider(MotorModel(linear_drag_xy_s_inv=1.0))

    assert hover.acceleration_xy_ned(
        (0.726,) * 4, (0.0, 0.0, 0.0), 0.01, (2.0, -1.0),
    ) == pytest.approx((0.0, 0.0), abs=1e-12)
    assert moving.acceleration_xy_ned(
        (0.726,) * 4, (0.0, 0.0, 0.0), 0.01, (2.0, -1.0),
    ) == pytest.approx((-2.0, 1.0), abs=1e-12)
