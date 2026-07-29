import pytest

from wise.hgdo import HighGainDisturbanceObserver
from wise.hgdo_replay import HGDO_EPSILON_CANDIDATES
from wise.robustness_replay import SingleOutlierObserver


@pytest.mark.parametrize("disturbance", [(0.0, 0.0), (0.8, -0.4)])
def test_hgdo_converges_without_peaking(disturbance):
    observer = HighGainDisturbanceObserver()
    velocity = [0.0, 0.0]
    output = None
    for _ in range(500):
        velocity = [
            velocity[index] + 0.01 * disturbance[index]
            for index in range(2)
        ]
        output = observer.update(tuple(velocity), (0.0, 0.0))

    assert output is not None
    assert output.valid
    assert output.disturbance_xy_m_s2 == pytest.approx(disturbance, abs=0.02)
    assert not output.saturated


def test_hgdo_search_covers_fast_feasible_boundary():
    assert 0.015 in HGDO_EPSILON_CANDIDATES


def test_hgdo_propagates_without_reusing_duplicate_measurement():
    observer = HighGainDisturbanceObserver()
    observer.reset((0.0, 0.0))
    observer.update((0.0, 0.0), (1.0, 0.0), sample_is_new=False)
    output = observer.update((0.01, 0.0), (1.0, 0.0))

    assert output.disturbance_xy_m_s2 == pytest.approx((0.0, 0.0), abs=1e-12)


def test_hgdo_recovers_after_single_velocity_outlier():
    observer = SingleOutlierObserver(
        HighGainDisturbanceObserver(),
        at_sample=50,
    )
    observer.reset((0.0, 0.0))
    output = None
    for _ in range(200):
        output = observer.update((0.0, 0.0), (0.0, 0.0))

    assert output is not None
    assert output.disturbance_xy_m_s2 == pytest.approx((0.0, 0.0), abs=0.01)
