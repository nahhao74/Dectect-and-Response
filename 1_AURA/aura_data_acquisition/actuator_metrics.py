"""Pure actuator telemetry helpers shared by the collector and unit tests."""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence


def finite_motor_channels(values: Iterable[object]) -> list[tuple[int, float]]:
    """Return ``(index, command)`` for finite motor commands only.

    PX4 ``ActuatorMotors.control`` pads unused channels with non-finite values.
    Those unused indices must not participate in motor headroom or saturation
    statistics.
    """

    channels: list[tuple[int, float]] = []
    for index, raw in enumerate(values):
        try:
            value = float(raw)
        except (TypeError, ValueError):
            continue
        if math.isfinite(value):
            channels.append((index, value))
    return channels


def active_saturation_values(
    motor_controls: Sequence[object],
    actuator_saturation: Sequence[object],
) -> list[int]:
    """Select allocator saturation flags for active motor channels only.

    ``ControlAllocatorStatus.actuator_saturation`` may contain entries for
    actuators that are not used by the current airframe.  Counting those padded
    entries can falsely report 100% hard saturation.  The active channel mask
    is derived from finite ``ActuatorMotors.control`` values.
    """

    active_indices = [index for index, _ in finite_motor_channels(motor_controls)]
    selected: list[int] = []
    for index in active_indices:
        if index >= len(actuator_saturation):
            continue
        try:
            value = int(actuator_saturation[index])
        except (TypeError, ValueError):
            continue
        selected.append(value)
    return selected


def summarize_actuators(
    motor_controls: Sequence[object],
    actuator_saturation: Sequence[object],
    near_upper_threshold: float = 0.95,
) -> dict[str, float | int]:
    """Compute actuator feasibility metrics from active motor channels."""

    channels = finite_motor_channels(motor_controls)
    controls = [value for _, value in channels]
    saturation = active_saturation_values(motor_controls, actuator_saturation)

    dynamic_count = sum(1 for value in saturation if abs(value) == 1)
    hard_count = sum(1 for value in saturation if abs(value) == 2)

    if controls:
        motor_min = min(controls)
        motor_max = max(controls)
        motor_mean = sum(controls) / len(controls)
        headrooms = [max(0.0, 1.0 - max(0.0, value)) for value in controls]
        headroom_min = min(headrooms)
        headroom_mean = sum(headrooms) / len(headrooms)
        near_upper_count = sum(
            1 for value in controls if value >= near_upper_threshold
        )
    else:
        motor_min = 0.0
        motor_max = 0.0
        motor_mean = 0.0
        headroom_min = 1.0
        headroom_mean = 1.0
        near_upper_count = 0

    return {
        "allocator_dynamic_saturation_count": dynamic_count,
        "allocator_hard_saturation_count": hard_count,
        "allocator_any_saturation": int(dynamic_count + hard_count > 0),
        "allocator_hard_saturation": int(hard_count > 0),
        "motor_valid_count": len(controls),
        "motor_command_min": motor_min,
        "motor_command_max": motor_max,
        "motor_command_mean": motor_mean,
        "motor_headroom_min": headroom_min,
        "motor_headroom_mean": headroom_mean,
        "motor_near_upper_count": near_upper_count,
    }
