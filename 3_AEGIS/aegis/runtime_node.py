from __future__ import annotations

import math
import os
import time
from typing import Any

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Vector3Stamped
from px4_msgs.msg import (
    ControlAllocatorStatus,
    TrajectorySetpoint,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from .core import (
    DEFAULT_HOVER_GAIN,
    DEFAULT_MOVING_GAIN,
    DEFAULT_MOVING_FAST_GAIN,
    AegisConfig,
    AegisEngine,
    AegisInput,
    ObserverSample,
)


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


def _diagnostic_values(message: DiagnosticArray) -> dict[str, str]:
    if not message.status:
        return {}
    return {item.key: item.value for item in message.status[0].values}


def _boolean(value: str | None) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes"}


def _finite_float(value: str | None) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 0.0
    return number if math.isfinite(number) else 0.0


def _aura_allows_compensation(
    values: dict[str, str],
    fresh: bool,
    mode: str = "HOVER",
) -> bool:
    return (
        fresh
        and _boolean(values.get("wind_active"))
        and (
            mode == "MOVING"
            or _boolean(values.get("persistent_active"))
        )
    )


def _allocator_hard_saturated(
    message: ControlAllocatorStatus | None,
) -> bool:
    return bool(
        message is not None
        and (
            not message.thrust_setpoint_achieved
            or not message.torque_setpoint_achieved
        )
    )


class AegisShadowNode(Node):
    def __init__(self) -> None:
        super().__init__("aegis_shadow")
        namespace = str(
            self.declare_parameter("vehicle_namespace", "uav_a").value
        ).strip("/")
        mode = str(self.declare_parameter(
            "mode", os.environ.get("PIPELINE_MODE", "HOVER"),
        ).value).upper()
        if mode not in {"HOVER", "MOVING"}:
            raise ValueError("mode must be HOVER or MOVING")
        preferred = str(
            self.declare_parameter(
                "preferred_observer", os.environ.get(
                    "WISE_OBSERVER", "UIO" if mode == "MOVING" else "HGDO",
                ),
            ).value
        ).upper()
        hover_gain = float(
            self.declare_parameter(
                "hover_gain",
                float(os.environ.get("AEGIS_HOVER_GAIN", DEFAULT_HOVER_GAIN)),
            ).value
        )
        moving_gain = float(
            self.declare_parameter(
                "moving_gain",
                float(os.environ.get("AEGIS_MOVING_GAIN", DEFAULT_MOVING_GAIN)),
            ).value
        )
        moving_fast_gain = float(
            self.declare_parameter(
                "moving_fast_gain", float(os.environ.get(
                    "AEGIS_MOVING_FAST_GAIN", DEFAULT_MOVING_FAST_GAIN,
                )),
            ).value
        )
        moving_fast_duration_s = float(
            self.declare_parameter(
                "moving_fast_duration_s",
                float(os.environ.get("AEGIS_MOVING_FAST_DURATION_S", "2.2")),
            ).value
        )
        moving_rearm_clear_s = float(
            self.declare_parameter(
                "moving_rearm_clear_s",
                float(os.environ.get("AEGIS_MOVING_REARM_CLEAR_S", "1.0")),
            ).value
        )
        moving_binary_confidence = str(
            self.declare_parameter(
                "moving_binary_confidence",
                os.environ.get("AEGIS_MOVING_BINARY_CONFIDENCE", "0"),
            ).value
        ).lower() in {"1", "true", "yes"}
        moving_confidence_exponent = float(
            self.declare_parameter(
                "moving_confidence_exponent",
                float(os.environ.get(
                    "AEGIS_MOVING_CONFIDENCE_EXPONENT", "1.0",
                )),
            ).value
        )
        moving_velocity_feedback_gain_s_inv = float(
            self.declare_parameter(
                "moving_velocity_feedback_gain_s_inv",
                float(os.environ.get(
                    "AEGIS_MOVING_VELOCITY_FEEDBACK_GAIN_S_INV", "0.0",
                )),
            ).value
        )
        moving_velocity_integral_gain_s2_inv = float(
            self.declare_parameter(
                "moving_velocity_integral_gain_s2_inv",
                float(os.environ.get(
                    "AEGIS_MOVING_VELOCITY_INTEGRAL_GAIN_S2_INV", "0.0",
                )),
            ).value
        )
        moving_velocity_integral_limit_m = float(
            self.declare_parameter(
                "moving_velocity_integral_limit_m",
                float(os.environ.get(
                    "AEGIS_MOVING_VELOCITY_INTEGRAL_LIMIT_M", "1.0",
                )),
            ).value
        )
        moving_velocity_derivative_gain = float(
            self.declare_parameter(
                "moving_velocity_derivative_gain",
                float(os.environ.get(
                    "AEGIS_MOVING_VELOCITY_DERIVATIVE_GAIN", "0.0",
                )),
            ).value
        )
        moving_velocity_derivative_filter_tau_s = float(
            self.declare_parameter(
                "moving_velocity_derivative_filter_tau_s",
                float(os.environ.get(
                    "AEGIS_MOVING_VELOCITY_DERIVATIVE_FILTER_TAU_S", "0.08",
                )),
            ).value
        )
        update_hz = float(self.declare_parameter(
            "update_hz", float(os.environ.get("AEGIS_UPDATE_HZ", "100.0")),
        ).value)
        dt_s = 1.0 / update_hz
        self.namespace_name = namespace
        self.mode = mode
        self.engine = AegisEngine(
            AegisConfig(
                mode=mode,
                preferred_observer=preferred,
                hover_gain=hover_gain,
                moving_gain=moving_gain,
                moving_fast_gain=moving_fast_gain,
                moving_fast_duration_s=moving_fast_duration_s,
                moving_rearm_clear_s=moving_rearm_clear_s,
                moving_binary_confidence=moving_binary_confidence,
                moving_confidence_exponent=moving_confidence_exponent,
                moving_velocity_feedback_gain_s_inv=(
                    moving_velocity_feedback_gain_s_inv
                ),
                moving_velocity_integral_gain_s2_inv=(
                    moving_velocity_integral_gain_s2_inv
                ),
                moving_velocity_integral_limit_m=(
                    moving_velocity_integral_limit_m
                ),
                moving_velocity_derivative_gain=(
                    moving_velocity_derivative_gain
                ),
                moving_velocity_derivative_filter_tau_s=(
                    moving_velocity_derivative_filter_tau_s
                ),
                allow_backup=_boolean(os.environ.get("AEGIS_ALLOW_BACKUP", "1")),
                observer_quality_min=float(os.environ.get(
                    "AEGIS_OBSERVER_QUALITY_MIN", "0.5",
                )),
                single_observer_agreement=float(os.environ.get(
                    "AEGIS_SINGLE_OBSERVER_AGREEMENT", "0.7",
                )),
                disagreement_limit_m_s2=float(os.environ.get(
                    "AEGIS_DISAGREEMENT_LIMIT_M_S2", "0.5",
                )),
                observer_norm_limit_m_s2=float(os.environ.get(
                    "AEGIS_OBSERVER_NORM_LIMIT_M_S2", "5.0",
                )),
                stale_limit_s=float(os.environ.get(
                    "AEGIS_STALE_LIMIT_S", "0.03",
                )),
                confidence_rise_per_s=float(os.environ.get(
                    "AEGIS_CONFIDENCE_RISE_PER_S", "2.0",
                )),
                confidence_fall_per_s=float(os.environ.get(
                    "AEGIS_CONFIDENCE_FALL_PER_S", "10.0",
                )),
                acceleration_axis_limit_m_s2=float(os.environ.get(
                    "AEGIS_ACCELERATION_AXIS_LIMIT_M_S2", "1.5",
                )),
                acceleration_norm_limit_m_s2=float(os.environ.get(
                    "AEGIS_ACCELERATION_NORM_LIMIT_M_S2", "2.0",
                )),
                acceleration_rate_limit_m_s3=float(os.environ.get(
                    "AEGIS_ACCELERATION_RATE_LIMIT_M_S3", "5.0",
                )),
                acceleration_fall_rate_limit_m_s3=float(os.environ.get(
                    "AEGIS_ACCELERATION_FALL_RATE_LIMIT_M_S3", "5.0",
                )),
                filter_alpha=float(os.environ.get(
                    "AEGIS_FILTER_ALPHA", "1.0",
                )),
                dt_s=dt_s,
            )
        )
        self.aura: dict[str, str] = {}
        self.aura_received_s = 0.0
        self.wise: dict[str, str] = {}
        self.wise_received_s = 0.0
        self.hgdo = ObserverSample(0.0, (0.0, 0.0), 0.0, False)
        self.uio = ObserverSample(0.0, (0.0, 0.0), 0.0, False)
        self.position: VehicleLocalPosition | None = None
        self.trajectory_setpoint: TrajectorySetpoint | None = None
        self.trajectory_setpoint_received_s = 0.0
        self.status: VehicleStatus | None = None
        self.land: VehicleLandDetected | None = None
        self.allocator: ControlAllocatorStatus | None = None
        self.publisher = self.create_publisher(
            Vector3Stamped,
            f"/{namespace}/aegis/compensation_shadow_ned",
            10,
        )
        self.diagnostics_publisher = self.create_publisher(
            DiagnosticArray,
            f"/{namespace}/aegis/diagnostics",
            10,
        )
        self.create_subscription(
            DiagnosticArray,
            f"/{namespace}/aura/detection",
            self._aura_callback,
            10,
        )
        self.create_subscription(
            DiagnosticArray,
            f"/{namespace}/wise/diagnostics",
            self._wise_callback,
            10,
        )
        self.create_subscription(
            Vector3Stamped,
            f"/{namespace}/wise/hgdo/disturbance_ned",
            self._hgdo_callback,
            10,
        )
        self.create_subscription(
            Vector3Stamped,
            f"/{namespace}/wise/uio/disturbance_ned",
            self._uio_callback,
            10,
        )
        self.create_subscription(
            VehicleLocalPosition,
            _topic(namespace, "fmu/out/vehicle_local_position", VehicleLocalPosition),
            lambda message: setattr(self, "position", message),
            PX4_QOS,
        )
        self.create_subscription(
            TrajectorySetpoint,
            _topic(namespace, "fmu/in/trajectory_setpoint", TrajectorySetpoint),
            self._trajectory_setpoint_callback,
            PX4_QOS,
        )
        self.create_subscription(
            VehicleStatus,
            _topic(namespace, "fmu/out/vehicle_status", VehicleStatus),
            lambda message: setattr(self, "status", message),
            PX4_QOS,
        )
        self.create_subscription(
            VehicleLandDetected,
            _topic(namespace, "fmu/out/vehicle_land_detected", VehicleLandDetected),
            lambda message: setattr(self, "land", message),
            PX4_QOS,
        )
        self.create_subscription(
            ControlAllocatorStatus,
            _topic(
                namespace,
                "fmu/out/control_allocator_status",
                ControlAllocatorStatus,
            ),
            lambda message: setattr(self, "allocator", message),
            PX4_QOS,
        )
        self.create_timer(dt_s, self._update)

    def _aura_callback(self, message: DiagnosticArray) -> None:
        self.aura = _diagnostic_values(message)
        self.aura_received_s = time.monotonic()

    def _wise_callback(self, message: DiagnosticArray) -> None:
        self.wise = _diagnostic_values(message)
        self.wise_received_s = time.monotonic()

    def _estimate(
        self,
        message: Vector3Stamped,
        observer: str,
    ) -> ObserverSample:
        now = time.monotonic()
        diagnostics_fresh = now - self.wise_received_s <= 0.2
        quality = _finite_float(self.wise.get(f"{observer}_quality"))
        valid = (
            diagnostics_fresh
            and _boolean(self.wise.get(f"{observer}_valid"))
            and all(math.isfinite(value) for value in (message.vector.x, message.vector.y))
        )
        return ObserverSample(
            timestamp_s=now,
            disturbance_ned_m_s2=(float(message.vector.x), float(message.vector.y)),
            quality=quality,
            valid=valid,
        )

    def _hgdo_callback(self, message: Vector3Stamped) -> None:
        self.hgdo = self._estimate(message, "hgdo")

    def _uio_callback(self, message: Vector3Stamped) -> None:
        self.uio = self._estimate(message, "uio")

    def _trajectory_setpoint_callback(
        self,
        message: TrajectorySetpoint,
    ) -> None:
        self.trajectory_setpoint = message
        self.trajectory_setpoint_received_s = time.monotonic()

    def _update(self) -> None:
        started_ns = time.perf_counter_ns()
        now = time.monotonic()
        aura_fresh = now - self.aura_received_s <= 0.03
        status = self.status
        position = self.position
        armed = bool(
            status is not None
            and int(status.arming_state) == VehicleStatus.ARMING_STATE_ARMED
        )
        offboard = bool(
            status is not None
            and int(status.nav_state) == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )
        estimator_valid = bool(
            position is not None and position.xy_valid and position.v_xy_valid
        )
        saturation = _allocator_hard_saturated(self.allocator)
        velocity_error = (0.0, 0.0)
        velocity_error_valid = False
        setpoint = self.trajectory_setpoint
        if (
            self.mode == "MOVING"
            and position is not None
            and setpoint is not None
            and now - self.trajectory_setpoint_received_s <= 0.05
        ):
            values = (
                float(setpoint.velocity[0]) - float(position.vx),
                float(setpoint.velocity[1]) - float(position.vy),
            )
            if all(math.isfinite(value) for value in values):
                velocity_error = values
                velocity_error_valid = True
        output = self.engine.update(AegisInput(
            timestamp_s=now,
            mode=self.aura.get("mode", ""),
            wind_active=_aura_allows_compensation(
                self.aura, aura_fresh, self.mode,
            ),
            aura_confidence=(
                _finite_float(self.aura.get("confidence")) if aura_fresh else 0.0
            ),
            aura_data_quality=(
                _finite_float(self.aura.get("data_quality")) if aura_fresh else 0.0
            ),
            aura_valid=aura_fresh and _boolean(self.aura.get("valid")),
            hgdo=self.hgdo,
            uio=self.uio,
            estimator_valid=estimator_valid,
            offboard_valid=offboard,
            armed=armed,
            landed=bool(self.land.landed) if self.land is not None else not armed,
            actuator_saturated=saturation,
            velocity_error_ned_m_s=velocity_error,
            velocity_error_valid=velocity_error_valid,
            reference_transition=_boolean(
                self.aura.get("reference_transition"),
            ),
        ))
        compensation = Vector3Stamped()
        compensation.header.stamp = self.get_clock().now().to_msg()
        compensation.header.frame_id = "ned"
        (
            compensation.vector.x,
            compensation.vector.y,
        ) = output.limited_compensation_ned_m_s2
        self.publisher.publish(compensation)
        self._publish_diagnostics(
            output,
            (time.perf_counter_ns() - started_ns) * 1e-6,
        )

    def _publish_diagnostics(self, output: Any, execution_ms: float) -> None:
        status = DiagnosticStatus()
        status.name = f"AEGIS {self.mode} shadow {self.namespace_name}"
        status.hardware_id = "sparrow_6cam"
        status.level = DiagnosticStatus.OK if output.valid else DiagnosticStatus.WARN
        status.message = output.fallback_state.value
        values = {
            "mode": self.mode,
            "valid": output.valid,
            "shadow_mode": True,
            "px4_setpoint_published": False,
            "selected_observer": output.selected_observer,
            "selected_disturbance_x_m_s2": (
                output.selected_disturbance_ned_m_s2[0]
            ),
            "selected_disturbance_y_m_s2": (
                output.selected_disturbance_ned_m_s2[1]
            ),
            "effective_confidence": output.effective_confidence,
            "raw_compensation_x_m_s2": output.raw_compensation_ned_m_s2[0],
            "raw_compensation_y_m_s2": output.raw_compensation_ned_m_s2[1],
            "compensation_x_m_s2": output.limited_compensation_ned_m_s2[0],
            "compensation_y_m_s2": output.limited_compensation_ned_m_s2[1],
            "velocity_feedback_x_m_s2": output.velocity_feedback_ned_m_s2[0],
            "velocity_feedback_y_m_s2": output.velocity_feedback_ned_m_s2[1],
            "velocity_proportional_x_m_s2": (
                output.velocity_proportional_ned_m_s2[0]
            ),
            "velocity_proportional_y_m_s2": (
                output.velocity_proportional_ned_m_s2[1]
            ),
            "velocity_integral_x_m_s2": output.velocity_integral_ned_m_s2[0],
            "velocity_integral_y_m_s2": output.velocity_integral_ned_m_s2[1],
            "velocity_derivative_x_m_s2": (
                output.velocity_derivative_ned_m_s2[0]
            ),
            "velocity_derivative_y_m_s2": (
                output.velocity_derivative_ned_m_s2[1]
            ),
            "velocity_error_rate_x_m_s2": (
                output.velocity_error_rate_ned_m_s2[0]
            ),
            "velocity_error_rate_y_m_s2": (
                output.velocity_error_rate_ned_m_s2[1]
            ),
            "velocity_error_integral_x_m": (
                output.velocity_error_integral_ned_m[0]
            ),
            "velocity_error_integral_y_m": (
                output.velocity_error_integral_ned_m[1]
            ),
            "saturated": output.saturated,
            "fallback_state": output.fallback_state.value,
            "execution_ms": execution_ms,
        }
        status.values = [
            KeyValue(key=key, value=str(value))
            for key, value in values.items()
        ]
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.diagnostics_publisher.publish(message)


def main() -> None:
    rclpy.init()
    node = AegisShadowNode()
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
