import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import pytest

from aegis.runtime_node import (
    _allocator_hard_saturated,
    _aura_allows_compensation,
    _boolean,
    _diagnostic_values,
    _finite_float,
)
from aegis.shadow_validate import (
    _moving_setpoint_metrics,
    _rate,
    _runtime_executions,
)
from px4_msgs.msg import ControlAllocatorStatus


def test_runtime_parses_aura_and_wise_diagnostics_contract():
    status = DiagnosticStatus()
    status.values = [
        KeyValue(key="valid", value="True"),
        KeyValue(key="confidence", value="0.9"),
    ]
    message = DiagnosticArray()
    message.status = [status]

    values = _diagnostic_values(message)

    assert _boolean(values["valid"])
    assert float(values["confidence"]) == 0.9
    assert _finite_float("nan") == 0.0
    assert _finite_float("corrupt") == 0.0
    assert _rate([(1.0, None), (1.01, None), (1.02, None)]) == pytest.approx(100.0)
    values["wind_active"] = "True"
    assert not _aura_allows_compensation(values, True)
    values["persistent_active"] = "True"
    assert _aura_allows_compensation(values, True)
    assert not _aura_allows_compensation(values, False)
    values["persistent_active"] = "False"
    assert _aura_allows_compensation(values, True, "MOVING")


def test_only_unachieved_allocator_setpoints_are_hard_saturation():
    status = ControlAllocatorStatus()
    status.thrust_setpoint_achieved = True
    status.torque_setpoint_achieved = True
    status.actuator_saturation[0] = 1

    assert not _allocator_hard_saturated(status)

    status.thrust_setpoint_achieved = False
    assert _allocator_hard_saturated(status)


def test_moving_runtime_gate_excludes_only_prevalid_startup():
    records = [
        (1.0, 100.0, {"valid": "False"}),
        (2.0, 0.2, {"valid": "True"}),
        (3.0, 4.0, {"valid": "False"}),
    ]

    assert _runtime_executions(records, "MOVING") == [0.2, 4.0]
    assert _runtime_executions(records, "HOVER") == [100.0, 0.2, 4.0]


def test_moving_setpoint_contract_keeps_velocity_and_applies_acceleration():
    metrics = _moving_setpoint_metrics([
        (1.0, -0.5, 0.2, -0.1),
        (1.0, -0.5, math.nan, math.nan),
    ])

    assert metrics["finite_velocity_messages"] == 2
    assert metrics["nonzero_acceleration_messages"] == 1
