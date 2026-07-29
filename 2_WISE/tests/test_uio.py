import pytest

from wise.uio import LipschitzUnknownInputObserver, UioConfig


def test_uio_has_stable_design_and_tracks_constant_disturbance():
    config = UioConfig()
    assert 0.0 < config.pole < 1.0

    observer = LipschitzUnknownInputObserver(config)
    velocity = [0.0, 0.0]
    output = None
    disturbance = (0.8, -0.4)
    for _ in range(500):
        velocity = [
            velocity[index] + config.dt_s * disturbance[index]
            for index in range(2)
        ]
        output = observer.update(tuple(velocity), (0.0, 0.0))

    assert output is not None
    assert output.valid
    assert output.disturbance_xy_m_s2 == pytest.approx(disturbance, abs=0.02)


def test_uio_propagates_without_reusing_duplicate_measurement():
    observer = LipschitzUnknownInputObserver()
    observer.reset((0.0, 0.0))
    observer.update((0.0, 0.0), (1.0, 0.0), sample_is_new=False)
    output = observer.update((0.02, 0.0), (1.0, 0.0))

    assert output.disturbance_xy_m_s2 == pytest.approx((0.0, 0.0), abs=1e-12)
