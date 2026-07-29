from types import SimpleNamespace

from aura_data_acquisition.stack_check import REQUIRED_RELATIVE_TOPICS, vehicle_ready


def test_vehicle_ready_requires_preflight_without_failsafe():
    assert vehicle_ready(SimpleNamespace(pre_flight_checks_pass=True, failsafe=False))
    assert not vehicle_ready(SimpleNamespace(pre_flight_checks_pass=False, failsafe=False))
    assert not vehicle_ready(SimpleNamespace(pre_flight_checks_pass=True, failsafe=True))
    assert not vehicle_ready(None)


def test_stack_requires_internal_px4_control_effort_topics():
    assert "fmu/out/vehicle_attitude_setpoint" in REQUIRED_RELATIVE_TOPICS
    assert "fmu/out/vehicle_local_position_setpoint" in REQUIRED_RELATIVE_TOPICS
