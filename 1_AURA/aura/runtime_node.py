from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Any

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from px4_msgs.msg import SensorCombined, VehicleAttitudeSetpoint, VehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from .hover_runtime import HoverTwoRateDetector, load_hover_runtime_config


PX4_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def _topic(namespace: str, base: str, message_type: Any) -> str:
    version = int(getattr(message_type, "MESSAGE_VERSION", 0))
    suffix = "" if version == 0 else f"_v{version}"
    return f"/{namespace.strip('/')}/{base}{suffix}"


def _sensor_timestamp_us(message: SensorCombined) -> int:
    return int(getattr(message, "timestamp_sample", message.timestamp))


class AuraHoverRuntimeNode(Node):
    def __init__(self) -> None:
        super().__init__("aura_hover_runtime")
        namespace = str(
            self.declare_parameter("vehicle_namespace", "uav_a").value
        ).strip("/")
        artifacts = str(self.declare_parameter("artifacts_dir", "").value)
        if not artifacts:
            raise ValueError("artifacts_dir parameter is required")
        self.namespace_name = namespace
        self.detector = HoverTwoRateDetector(
            load_hover_runtime_config(Path(artifacts).expanduser().resolve())
        )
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
        if (
            message is None
            or not self._armed()
            or time.monotonic() - self.attitude_received_s > 0.05
        ):
            self.detector.reset()
            return
        self.detector.update_effort(
            float(message.timestamp) * 1e-6,
            (float(message.roll_body), float(message.pitch_body)),
        )

    def _imu_callback(self, message: SensorCombined) -> None:
        acceleration = list(message.accelerometer_m_s2)
        timestamp_s = _sensor_timestamp_us(message) * 1e-6
        if len(acceleration) < 2 or not self._armed():
            self.detector.reset()
            self._publish(timestamp_s, False)
            return
        output = self.detector.update_imu(
            timestamp_s,
            (float(acceleration[0]), float(acceleration[1])),
        )
        fresh_effort = (
            self.attitude_setpoint is not None
            and time.monotonic() - self.attitude_received_s <= 0.05
        )
        self._publish_output(output, fresh_effort)

    def _publish(self, timestamp_s: float, valid: bool) -> None:
        self._publish_values(
            timestamp_s, False, False, 0.0, 0.0, 0.0, valid,
        )

    def _publish_output(self, output: Any, fresh_effort: bool) -> None:
        valid = bool(output.valid and fresh_effort and self._armed())
        self._publish_values(
            output.timestamp_s,
            bool(output.wind_active and valid),
            bool(output.persistent_active and valid),
            float(output.confidence if valid else 0.0),
            float(output.fast_score),
            float(output.persistent_score),
            valid,
        )

    def _publish_values(
        self,
        timestamp_s: float,
        wind_active: bool,
        persistent_active: bool,
        confidence: float,
        fast_score: float,
        persistent_score: float,
        valid: bool,
    ) -> None:
        status = DiagnosticStatus()
        status.name = f"AURA HOVER runtime {self.namespace_name}"
        status.hardware_id = "sparrow_6cam"
        status.level = DiagnosticStatus.OK if valid else DiagnosticStatus.WARN
        status.message = "live detection" if valid else "not ready or stale"
        values = {
            "timestamp_us": int(timestamp_s * 1e6),
            "mode": "HOVER",
            "wind_active": wind_active,
            "persistent_active": persistent_active,
            "confidence": confidence,
            "data_quality": 1.0 if valid else 0.0,
            "fast_score": fast_score,
            "persistent_score": persistent_score,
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
    node = AuraHoverRuntimeNode()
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
