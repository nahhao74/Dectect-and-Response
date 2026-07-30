import math
import inspect

from geometry_msgs.msg import Vector3Stamped

from aura_data_acquisition.collector import DatasetCollector, validated_aegis_acceleration


def test_moving_setpoint_uses_validated_aegis_acceleration():
    source = inspect.getsource(DatasetCollector._publish_velocity_setpoint)
    assert "validated_aegis_acceleration(" in source


def test_aegis_acceleration_is_fail_closed():
    message = Vector3Stamped()
    message.vector.x = 0.2
    message.vector.y = -0.1

    assert validated_aegis_acceleration(message, 0.01, True, 0.5)[:2] == (
        0.2,
        -0.1,
    )
    assert all(math.isnan(value) for value in validated_aegis_acceleration(
        message, 0.04, True, 0.5
    ))
    assert all(math.isnan(value) for value in validated_aegis_acceleration(
        message, 0.01, False, 0.5
    ))

    message.vector.x = 0.6
    assert all(math.isnan(value) for value in validated_aegis_acceleration(
        message, 0.01, True, 0.5
    ))

    assert validated_aegis_acceleration(message, 0.01, True, 2.0)[:2] == (
        0.6,
        -0.1,
    )
