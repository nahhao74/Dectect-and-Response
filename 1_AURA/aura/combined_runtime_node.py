from __future__ import annotations

import math
import os
import time
from dataclasses import replace
from pathlib import Path
from typing import Any

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from px4_msgs.msg import (
    SensorCombined,
    TrajectorySetpoint,
    VehicleAttitudeSetpoint,
    VehicleStatus,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from aura_data_acquisition.common import package_share

from .hover_runtime import HoverTwoRateDetector, load_hover_runtime_config
from .interfaces import AuraInput, FlightModeXY
from .mode_manager import ModeManager, load_mode_manager_config
from .moving_runtime import (
    MovingFastDetector,
    ReferenceTransitionGate,
    load_moving_runtime_config,
)
from .runtime_node import PX4_QOS, _sensor_timestamp_us, _topic


def _command_ready(
    mode: FlightModeXY,
    command_valid: bool,
    command_age_s: float,
) -> bool:
    return bool(
        mode is FlightModeXY.HOVER
        or (command_valid and command_age_s <= 0.10)
    )


def _control_mode_hint(
    position: list[float],
    velocity: list[float],
) -> FlightModeXY | None:
    if len(position) >= 2 and all(
        math.isfinite(float(value)) for value in position[:2]
    ):
        return FlightModeXY.HOVER
    if len(velocity) >= 2 and all(
        math.isfinite(float(value)) for value in velocity[:2]
    ):
        return FlightModeXY.MOVING
    return None


def _bounded_hover_alarm(
    wind_active: bool,
    fast_score: float,
    fast_threshold: float,
    timestamp_s: float,
    last_fast_s: float,
    max_hold_s: float,
) -> tuple[bool, float]:
    if wind_active and fast_score >= fast_threshold:
        last_fast_s = timestamp_s
    return bool(
        wind_active and timestamp_s - last_fast_s <= max_hold_s
    ), last_fast_s


class AuraCombinedRuntimeNode(Node):
    """Mode-isolated runtime for the frozen HOVER and MOVING detectors."""

    def __init__(self) -> None:
        super().__init__("aura_runtime")
        namespace = str(
            self.declare_parameter("vehicle_namespace", "uav_a").value
        ).strip("/")
        artifacts = str(self.declare_parameter(
            "artifacts_dir", os.environ.get("AURA_ARTIFACTS_DIR", ""),
        ).value)
        model_config = Path(str(self.declare_parameter(
            "model_config",
            os.environ.get(
                "AURA_MODEL_CONFIG", str(package_share() / "config/model.yaml"),
            ),
        ).value)).expanduser().resolve()
        if not artifacts:
            raise ValueError("artifacts_dir parameter is required")
        self.hover_persistent_hold_max_s = float(self.declare_parameter(
            "hover_persistent_hold_max_s",
            float(os.environ.get("AURA_HOVER_PERSISTENT_HOLD_MAX_S", "0.75")),
        ).value)
        if (
            not math.isfinite(self.hover_persistent_hold_max_s)
            or self.hover_persistent_hold_max_s <= 0.0
        ):
            raise ValueError(
                "hover_persistent_hold_max_s must be finite and positive",
            )
        artifacts_dir = Path(artifacts).expanduser().resolve()
        self.namespace_name = namespace
        hover = load_hover_runtime_config(artifacts_dir)
        hover = replace(
            hover,
            warmup_s=float(os.environ.get("AURA_HOVER_WARMUP_S", hover.warmup_s)),
            fast_threshold=float(os.environ.get(
                "AURA_HOVER_FAST_THRESHOLD", hover.fast_threshold,
            )),
            persistent_decay=float(os.environ.get(
                "AURA_HOVER_PERSISTENT_DECAY", hover.persistent_decay,
            )),
            persistent_kappa=float(os.environ.get(
                "AURA_HOVER_PERSISTENT_KAPPA", hover.persistent_kappa,
            )),
            persistent_clip=float(os.environ.get(
                "AURA_HOVER_PERSISTENT_CLIP", hover.persistent_clip,
            )),
            persistent_threshold=float(os.environ.get(
                "AURA_HOVER_PERSISTENT_THRESHOLD", hover.persistent_threshold,
            )),
            clear_dwell_s=float(os.environ.get(
                "AURA_HOVER_CLEAR_DWELL_S", hover.clear_dwell_s,
            )),
        )
        moving = load_moving_runtime_config(artifacts_dir)
        moving = replace(
            moving,
            warmup_s=float(os.environ.get("AURA_MOVING_WARMUP_S", moving.warmup_s)),
            fast_threshold=float(os.environ.get(
                "AURA_MOVING_FAST_THRESHOLD", moving.fast_threshold,
            )),
            clear_dwell_s=float(os.environ.get(
                "AURA_MOVING_CLEAR_DWELL_S", moving.clear_dwell_s,
            )),
            transition_scale=float(os.environ.get(
                "AURA_MOVING_TRANSITION_SCALE", moving.transition_scale,
            )),
        )
        mode_config = load_mode_manager_config(model_config)
        mode_config = replace(
            mode_config,
            hover_max_speed_m_s=float(os.environ.get(
                "AURA_MODE_HOVER_MAX_SPEED_M_S", mode_config.hover_max_speed_m_s,
            )),
            moving_min_speed_m_s=float(os.environ.get(
                "AURA_MODE_MOVING_MIN_SPEED_M_S", mode_config.moving_min_speed_m_s,
            )),
            enter_samples=int(os.environ.get(
                "AURA_MODE_ENTER_SAMPLES", mode_config.enter_samples,
            )),
            exit_samples=int(os.environ.get(
                "AURA_MODE_EXIT_SAMPLES", mode_config.exit_samples,
            )),
            startup_mode=FlightModeXY(os.environ.get(
                "AURA_MODE_STARTUP_MODE", mode_config.startup_mode.value,
            )),
        )
        self.hover_detector = HoverTwoRateDetector(hover)
        self.moving_detector = MovingFastDetector(moving)
        self.mode_manager = ModeManager(mode_config)
        self.transition_gate = ReferenceTransitionGate(float(os.environ.get(
            "AURA_MOVING_REFERENCE_TRANSITION_FILTER_TAU_S", "0.15",
        )))
        self.mode = self.mode_manager.mode
        self.mode_transition_pending = False
        self.mode_entered_s = time.monotonic()
        self.last_hover_fast_s = -math.inf
        self.command_received_s = 0.0
        self.command_valid = False
        self.attitude_setpoint: VehicleAttitudeSetpoint | None = None
        self.attitude_received_s = 0.0
        self.status: VehicleStatus | None = None
        self.status_received_s = 0.0
        self.publisher = self.create_publisher(
            DiagnosticArray,
            f"/{namespace}/aura/detection",
            10,
        )
        self.create_subscription(
            SensorCombined,
            _topic(namespace, "fmu/out/sensor_combined", SensorCombined),
            self._imu_callback,
            PX4_QOS,
        )
        self.create_subscription(
            TrajectorySetpoint,
            _topic(
                namespace,
                "fmu/in/trajectory_setpoint",
                TrajectorySetpoint,
            ),
            self._command_callback,
            PX4_QOS,
        )
        self.create_subscription(
            VehicleAttitudeSetpoint,
            _topic(
                namespace,
                "fmu/out/vehicle_attitude_setpoint",
                VehicleAttitudeSetpoint,
            ),
            self._attitude_callback,
            PX4_QOS,
        )
        self.create_subscription(
            VehicleStatus,
            _topic(namespace, "fmu/out/vehicle_status", VehicleStatus),
            self._status_callback,
            PX4_QOS,
        )
        self.create_timer(0.01, self._effort_update)

    def _command_callback(self, message: TrajectorySetpoint) -> None:
        position = list(message.position)
        velocity = list(message.velocity)
        received_s = time.monotonic()
        self.command_received_s = received_s
        self.command_valid = bool(
            len(velocity) >= 2
            and math.isfinite(float(velocity[0]))
            and math.isfinite(float(velocity[1]))
        )
        if not self.command_valid:
            self.transition_gate.reset()
            velocity_xy = 0.0, 0.0
        else:
            velocity_xy = float(velocity[0]), float(velocity[1])
            self.transition_gate.update(received_s, velocity_xy)
        hint = _control_mode_hint(position, velocity)
        selected = (
            self.mode_manager.update_mode_hint(hint)
            if hint is not None
            else self.mode_manager.update(AuraInput(
                timestamp_us=int(received_s * 1e6),
                sample_is_new=True,
                command_valid=self.command_valid,
                vx_ref_body_flu_m_s=velocity_xy[0],
                vy_ref_body_flu_m_s=velocity_xy[1],
                vx_meas_body_flu_m_s=0.0,
                vy_meas_body_flu_m_s=0.0,
                roll_rad=0.0,
                pitch_rad=0.0,
                yaw_rad=0.0,
                thrust=0.0,
            ))
        )
        self.mode_transition_pending = bool(
            hint is not None and hint is not selected
        )
        if selected is not self.mode:
            self.mode = selected
            self.mode_entered_s = received_s
            self.last_hover_fast_s = -math.inf
            self.hover_detector.reset()
            self.moving_detector.reset()

    def _attitude_callback(self, message: VehicleAttitudeSetpoint) -> None:
        self.attitude_setpoint = message
        self.attitude_received_s = time.monotonic()

    def _status_callback(self, message: VehicleStatus) -> None:
        self.status = message
        self.status_received_s = time.monotonic()

    def _armed(self) -> bool:
        return (
            self.status is not None
            and time.monotonic() - self.status_received_s <= 2.0
            and int(self.status.arming_state)
            == VehicleStatus.ARMING_STATE_ARMED
        )

    def _effort_update(self) -> None:
        message = self.attitude_setpoint
        if self.mode is not FlightModeXY.HOVER:
            return
        if (
            message is None
            or not self._armed()
            or time.monotonic() - self.attitude_received_s > 0.05
        ):
            self.hover_detector.reset()
            return
        self.hover_detector.update_effort(
            float(message.timestamp) * 1e-6,
            (float(message.roll_body), float(message.pitch_body)),
        )

    def _imu_callback(self, message: SensorCombined) -> None:
        acceleration = list(message.accelerometer_m_s2)
        timestamp_s = _sensor_timestamp_us(message) * 1e-6
        received_s = time.monotonic()
        ready = bool(
            len(acceleration) >= 2
            and self._armed()
            and _command_ready(
                self.mode,
                self.command_valid,
                received_s - self.command_received_s,
            )
        )
        if not ready:
            self.last_hover_fast_s = -math.inf
            self.hover_detector.reset()
            self.moving_detector.reset()
            self._publish(timestamp_s, False)
            return
        acceleration_xy = float(acceleration[0]), float(acceleration[1])
        transition = self.transition_gate.active(received_s)
        if self.mode_transition_pending:
            self._publish_values(
                timestamp_s,
                False,
                False,
                0.0,
                0.0,
                0.0,
                transition,
                True,
            )
            return
        if self.mode is FlightModeXY.HOVER:
            output = self.hover_detector.update_imu(
                timestamp_s,
                acceleration_xy,
            )
            fresh_effort = bool(
                self.attitude_setpoint is not None
                and received_s - self.attitude_received_s <= 0.05
            )
            valid = bool(output.valid and fresh_effort)
            wind_active, self.last_hover_fast_s = _bounded_hover_alarm(
                bool(output.wind_active and valid),
                float(output.fast_score),
                self.hover_detector.config.fast_threshold,
                output.timestamp_s,
                self.last_hover_fast_s,
                self.hover_persistent_hold_max_s,
            )
            self._publish_values(
                output.timestamp_s,
                wind_active,
                bool(output.persistent_active and wind_active),
                float(output.confidence if wind_active else 0.0),
                float(output.fast_score),
                float(output.persistent_score),
                transition,
                valid,
            )
            return
        output = self.moving_detector.update(
            timestamp_s,
            acceleration_xy,
            reference_transition=transition,
        )
        self._publish_values(
            output.timestamp_s,
            bool(output.wind_active and output.valid),
            False,
            float(output.confidence if output.valid else 0.0),
            float(output.fast_score),
            0.0,
            transition,
            bool(output.valid),
        )

    def _publish(self, timestamp_s: float, valid: bool) -> None:
        self._publish_values(
            timestamp_s, False, False, 0.0, 0.0, 0.0, False, valid,
        )

    def _publish_values(
        self,
        timestamp_s: float,
        wind_active: bool,
        persistent_active: bool,
        confidence: float,
        fast_score: float,
        persistent_score: float,
        reference_transition: bool,
        valid: bool,
    ) -> None:
        status = DiagnosticStatus()
        status.name = f"AURA runtime {self.namespace_name}"
        status.hardware_id = "sparrow_6cam"
        status.level = DiagnosticStatus.OK if valid else DiagnosticStatus.WARN
        status.message = "live detection" if valid else "not ready or stale"
        values = {
            "timestamp_us": int(timestamp_s * 1e6),
            "mode": self.mode.value,
            "wind_active": wind_active,
            "persistent_active": persistent_active,
            "confidence": confidence,
            "data_quality": 1.0 if valid else 0.0,
            "fast_score": fast_score,
            "persistent_score": persistent_score,
            "reference_transition": reference_transition,
            "mode_age_s": max(0.0, time.monotonic() - self.mode_entered_s),
            "valid": valid,
        }
        status.values = [
            KeyValue(key=key, value=str(value))
            for key, value in values.items()
        ]
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.publisher.publish(message)


def main() -> None:
    rclpy.init()
    node = AuraCombinedRuntimeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
