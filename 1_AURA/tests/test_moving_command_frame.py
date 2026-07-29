import math

from aura_data_acquisition.collector_common import (
    cross_track_corrected_ned_velocity,
    moving_yaw_targets,
    sparrow_visual_velocity_to_body_flu,
)


def test_sparrow_visual_forward_and_cross_track_correction():
    assert sparrow_visual_velocity_to_body_flu(0.65, 0.0, 0.0, 0.0) == (
        0.0, -0.65, 0.0, 0.0,
    )
    north, east = cross_track_corrected_ned_velocity(
        -0.65, 0.0, -2.0, 0.4, 0.0, 0.0, 0.25, 0.12,
    )
    assert north == -0.65
    assert abs(east + 0.1) < 1.0e-12


def test_corridor_can_hold_yaw_without_commanding_yaw_rate():
    yaw, yaw_rate = moving_yaw_targets({"yaw_ned_rad": math.pi / 2.0}, 0.0)
    assert yaw == math.pi / 2.0
    assert math.isnan(yaw_rate)

    yaw, yaw_rate = moving_yaw_targets({}, 0.2)
    assert math.isnan(yaw)
    assert yaw_rate == -0.2
