from __future__ import annotations

import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from px4_msgs.msg import SensorCombined, TrajectorySetpoint, VehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .moving_runtime import (
    MovingFastDetector,
    ReferenceTransitionGate,
    load_moving_runtime_config,
)
from .runtime_node import PX4_QOS, _sensor_timestamp_us, _topic


class AuraMovingRuntimeNode(Node):
    def __init__(self) -> None:
        super().__init__("aura_moving_runtime")
        namespace = str(
            self.declare_parameter("vehicle_namespace", "uav_a").value
        ).strip("/")
        artifacts = str(self.declare_parameter("artifacts_dir", "").value)
        if not artifacts:
            raise ValueError("artifacts_dir parameter is required")
        self.namespace_name = namespace
        self.detector = MovingFastDetector(
            load_moving_runtime_config(Path(artifacts).expanduser().resolve())
        )
        self.transition_gate = ReferenceTransitionGate()
        self.status: VehicleStatus | None = None
        self.status_received_s = 0.0
        self.command_received_s = 0.0
        self.publisher = self.create_publisher(
            DiagnosticArray, f"/{namespace}/aura/moving_detection", 10,
        )
        self.create_subscription(
            SensorCombined,
            _topic(namespace, "fmu/out/sensor_combined", SensorCombined),
            self._imu_callback,
            PX4_QOS,
        )
        self.create_subscription(
            TrajectorySetpoint,
            _topic(namespace, "fmu/in/trajectory_setpoint", TrajectorySetpoint),
            self._command_callback,
            PX4_QOS,
        )
        self.create_subscription(
            VehicleStatus,
            _topic(namespace, "fmu/out/vehicle_status", VehicleStatus),
            self._status_callback,
            PX4_QOS,
        )

    def _command_callback(self, message: TrajectorySetpoint) -> None:
        velocity = list(message.velocity)
        if len(velocity) < 2:
            self.transition_gate.reset()
            return
        received_s = time.monotonic()
        self.transition_gate.update(
            received_s,
            (float(velocity[0]), float(velocity[1])),
        )
        self.command_received_s = received_s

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

    def _imu_callback(self, message: SensorCombined) -> None:
        acceleration = list(message.accelerometer_m_s2)
        timestamp_s = _sensor_timestamp_us(message) * 1e-6
        received_s = time.monotonic()
        command_fresh = received_s - self.command_received_s <= 0.10
        if len(acceleration) < 2 or not self._armed() or not command_fresh:
            self.detector.reset()
            self._publish(timestamp_s, False, False, 0.0, 0.0, 0.0)
            return
        transition = self.transition_gate.active(received_s)
        output = self.detector.update(
            timestamp_s,
            (float(acceleration[0]), float(acceleration[1])),
            reference_transition=transition,
        )
        valid = bool(output.valid and self._armed() and command_fresh)
        self._publish(
            output.timestamp_s,
            bool(output.wind_active and valid),
            valid,
            float(output.confidence if valid else 0.0),
            float(output.fast_score),
            float(output.confirmed_score),
            transition,
        )

    def _publish(
        self,
        timestamp_s: float,
        wind_active: bool,
        valid: bool,
        confidence: float,
        fast_score: float,
        confirmed_score: float,
        reference_transition: bool = False,
    ) -> None:
        status = DiagnosticStatus()
        status.name = f"AURA MOVING runtime {self.namespace_name}"
        status.hardware_id = "sparrow_6cam"
        status.level = DiagnosticStatus.OK if valid else DiagnosticStatus.WARN
        status.message = "live detection" if valid else "not ready or stale"
        values = {
            "timestamp_us": int(timestamp_s * 1e6),
            "mode": "MOVING",
            "wind_active": wind_active,
            "persistent_active": False,
            "confidence": confidence,
            "data_quality": 1.0 if valid else 0.0,
            "fast_score": fast_score,
            "confirmed_score": confirmed_score,
            "reference_transition": reference_transition,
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
    node = AuraMovingRuntimeNode()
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
