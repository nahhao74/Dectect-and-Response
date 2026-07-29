from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass
from typing import Any

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Vector3Stamped
from px4_msgs.msg import (
    ActuatorMotors,
    VehicleAttitude,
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

from .dynamics import MotorModel, NominalDynamicsProvider
from .hgdo import HgdoConfig, HighGainDisturbanceObserver
from .moving_replay import MovingCalibration, MovingCalibrationConfig
from .uio import LipschitzUnknownInputObserver, UioConfig


PX4_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def _topic(namespace: str, base: str, message_type: Any) -> str:
    namespace = namespace.strip("/")
    version = int(getattr(message_type, "MESSAGE_VERSION", 0))
    suffix = "" if version == 0 else f"_v{version}"
    return f"/{namespace}/{base}{suffix}"


def _quaternion_to_rpy(q: list[float]) -> tuple[float, float, float]:
    w, x, y, z = (float(value) for value in q)
    roll = math.atan2(
        2.0 * (w * x + y * z),
        1.0 - 2.0 * (x * x + y * y),
    )
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )
    return roll, pitch, yaw


def _vehicle_is_armed(message: Any) -> bool:
    return int(getattr(message, "arming_state", -1)) == VehicleStatus.ARMING_STATE_ARMED


def _observer_disagreement(hgdo: Any, uio: Any) -> float:
    return math.hypot(*(
        hgdo.disturbance_xy_m_s2[index] - uio.disturbance_xy_m_s2[index]
        for index in range(2)
    ))


def _mode_environment(mode: str, name: str, default: float) -> float:
    return float(os.environ.get(f"WISE_{mode}_{name}", str(default)))


def _aura_context(message: DiagnosticArray | None) -> tuple[str, bool, bool] | None:
    if message is None or not message.status:
        return None
    values = {item.key: item.value for item in message.status[0].values}
    if not {"mode", "wind_active", "valid"} <= values.keys():
        return None
    boolean = lambda value: value.strip().lower() == "true"
    return values["mode"].upper(), boolean(values["wind_active"]), boolean(values["valid"])


@dataclass(slots=True)
class Latest:
    message: Any | None = None
    received_s: float = 0.0

    def set(self, message: Any) -> None:
        self.message = message
        self.received_s = time.monotonic()

    def fresh(self, maximum_age_s: float) -> bool:
        return self.message is not None and (
            time.monotonic() - self.received_s <= maximum_age_s
        )


class WiseShadowNode(Node):
    def __init__(self) -> None:
        super().__init__("wise_shadow")
        namespace = str(
            self.declare_parameter("vehicle_namespace", "uav_a").value
        ).strip("/")
        update_hz = float(self.declare_parameter(
            "update_hz", float(os.environ.get("WISE_UPDATE_HZ", "100.0")),
        ).value)
        mode = str(self.declare_parameter(
            "mode", os.environ.get("PIPELINE_MODE", "HOVER"),
        ).value).upper()
        if mode not in {"HOVER", "MOVING"}:
            raise ValueError("mode must be HOVER or MOVING")
        epsilon = float(self.declare_parameter(
            "hgdo_epsilon", _mode_environment(
                mode, "HGDO_EPSILON", 0.020 if mode == "MOVING" else 0.015,
            ),
        ).value)
        bandwidth = float(
            self.declare_parameter(
                "uio_bandwidth_rad_s", _mode_environment(
                    mode, "UIO_BANDWIDTH_RAD_S",
                    70.0 if mode == "MOVING" else 80.0,
                ),
            ).value
        )
        self.maximum_input_age_s = float(
            self.declare_parameter(
                "maximum_input_age_s",
                float(os.environ.get("WISE_MAXIMUM_INPUT_AGE_S", "0.05")),
            ).value
        )
        self.namespace_name = namespace
        self.mode = mode
        self.dt_s = 1.0 / update_hz
        self.position = Latest()
        self.attitude = Latest()
        self.motors = Latest()
        self.status = Latest()
        self.aura = Latest()
        self.last_position_timestamp_us: int | None = None
        moving_drag = float(self.declare_parameter(
            "moving_drag_xy_s_inv", _mode_environment(
                "MOVING", "DRAG_XY_S_INV", 1.0601694155773649,
            ),
        ).value)
        self.dynamics = NominalDynamicsProvider(MotorModel(
            linear_drag_xy_s_inv=moving_drag if mode == "MOVING" else 0.0,
        ))
        self.hgdo = HighGainDisturbanceObserver(HgdoConfig(
            dt_s=self.dt_s,
            epsilon=epsilon,
            alpha_1=_mode_environment(mode, "HGDO_ALPHA_1", 2.0),
            alpha_2=_mode_environment(mode, "HGDO_ALPHA_2", 1.0),
            innovation_limit_m_s=_mode_environment(
                mode, "HGDO_INNOVATION_LIMIT_M_S", 0.5,
            ),
            disturbance_limit_m_s2=_mode_environment(
                mode, "HGDO_DISTURBANCE_LIMIT_M_S2", 5.0,
            ),
            disturbance_rate_limit_m_s3=_mode_environment(
                mode, "HGDO_DISTURBANCE_RATE_LIMIT_M_S3", 20.0,
            ),
            startup_ramp_s=_mode_environment(
                mode, "HGDO_STARTUP_RAMP_S", 0.25,
            ),
        ))
        self.uio = LipschitzUnknownInputObserver(
            UioConfig(
                dt_s=self.dt_s,
                bandwidth_rad_s=bandwidth,
                disturbance_limit_m_s2=_mode_environment(
                    mode, "UIO_DISTURBANCE_LIMIT_M_S2", 5.0,
                ),
                disturbance_rate_limit_m_s3=_mode_environment(
                    mode, "UIO_DISTURBANCE_RATE_LIMIT_M_S3", 20.0,
                ),
                startup_ramp_s=_mode_environment(
                    mode, "UIO_STARTUP_RAMP_S", 0.25,
                ),
            ),
        )
        self.hgdo_calibration = self.uio_calibration = None
        if mode == "MOVING":
            self.hgdo_calibration = MovingCalibration(MovingCalibrationConfig(
                dt_s=self.dt_s,
                baseline_tau_s=float(self.declare_parameter(
                    "moving_hgdo_baseline_tau_s", _mode_environment(
                        "MOVING", "HGDO_BASELINE_TAU_S", 0.1,
                    ),
                ).value),
                output_gain=float(self.declare_parameter(
                    "moving_hgdo_output_gain", _mode_environment(
                        "MOVING", "HGDO_OUTPUT_GAIN", 1.17,
                    ),
                ).value),
                baseline_warmup_s=float(os.environ.get(
                    "WISE_MOVING_CALIBRATION_BASELINE_WARMUP_S", "1.0",
                )),
                baseline_residual_gate_m_s2=float(os.environ.get(
                    "WISE_MOVING_CALIBRATION_BASELINE_RESIDUAL_GATE_M_S2", "0.20",
                )),
            ))
            self.uio_calibration = MovingCalibration(MovingCalibrationConfig(
                dt_s=self.dt_s,
                baseline_tau_s=float(self.declare_parameter(
                    "moving_uio_baseline_tau_s", _mode_environment(
                        "MOVING", "UIO_BASELINE_TAU_S", 0.2,
                    ),
                ).value),
                output_gain=float(self.declare_parameter(
                    "moving_uio_output_gain", _mode_environment(
                        "MOVING", "UIO_OUTPUT_GAIN", 1.50,
                    ),
                ).value),
                baseline_warmup_s=float(os.environ.get(
                    "WISE_MOVING_CALIBRATION_BASELINE_WARMUP_S", "1.0",
                )),
                baseline_residual_gate_m_s2=float(os.environ.get(
                    "WISE_MOVING_CALIBRATION_BASELINE_RESIDUAL_GATE_M_S2", "0.20",
                )),
            ))
        self.hgdo_publisher = self.create_publisher(
            Vector3Stamped,
            f"/{namespace}/wise/hgdo/disturbance_ned",
            10,
        )
        self.uio_publisher = self.create_publisher(
            Vector3Stamped,
            f"/{namespace}/wise/uio/disturbance_ned",
            10,
        )
        self.diagnostics_publisher = self.create_publisher(
            DiagnosticArray,
            f"/{namespace}/wise/diagnostics",
            10,
        )
        self.create_subscription(
            VehicleLocalPosition,
            _topic(namespace, "fmu/out/vehicle_local_position", VehicleLocalPosition),
            self.position.set,
            PX4_QOS,
        )
        self.create_subscription(
            VehicleAttitude,
            _topic(namespace, "fmu/out/vehicle_attitude", VehicleAttitude),
            self.attitude.set,
            PX4_QOS,
        )
        self.create_subscription(
            ActuatorMotors,
            _topic(namespace, "fmu/out/actuator_motors", ActuatorMotors),
            self.motors.set,
            PX4_QOS,
        )
        self.create_subscription(
            VehicleStatus,
            _topic(namespace, "fmu/out/vehicle_status", VehicleStatus),
            self.status.set,
            PX4_QOS,
        )
        if mode == "MOVING":
            self.create_subscription(
                DiagnosticArray,
                f"/{namespace}/aura/detection",
                self.aura.set,
                10,
            )
        self.timer = self.create_timer(self.dt_s, self._update)
        self.last_diagnostic_s = 0.0

    def _reset(self, reset_calibration: bool = True) -> None:
        self.dynamics.reset()
        self.hgdo.reset()
        self.uio.reset()
        if reset_calibration and self.hgdo_calibration is not None:
            self.hgdo_calibration.reset()
        if reset_calibration and self.uio_calibration is not None:
            self.uio_calibration.reset()
        self.last_position_timestamp_us = None

    def _inputs(self) -> tuple[Any, Any, Any] | None:
        if not (
            self.position.fresh(self.maximum_input_age_s)
            and self.attitude.fresh(self.maximum_input_age_s)
            and self.motors.fresh(self.maximum_input_age_s)
            and self.status.fresh(2.0)
        ):
            return None
        position = self.position.message
        attitude = self.attitude.message
        motors = self.motors.message
        if (
            position is None
            or attitude is None
            or motors is None
            or not bool(position.xy_valid and position.v_xy_valid)
            or not _vehicle_is_armed(self.status.message)
        ):
            return None
        values = [float(motors.control[index]) for index in range(4)]
        if not all(math.isfinite(value) and value >= 0.0 for value in values):
            return None
        return position, attitude, values

    def _publish_estimate(
        self,
        publisher: Any,
        estimate: tuple[float, float],
    ) -> None:
        message = Vector3Stamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "ned"
        message.vector.x, message.vector.y = estimate
        publisher.publish(message)

    def _publish_diagnostics(
        self,
        valid: bool,
        reason: str,
        execution_ms: float = 0.0,
        hgdo: Any | None = None,
        uio: Any | None = None,
        hgdo_estimate: tuple[float, float] | None = None,
        uio_estimate: tuple[float, float] | None = None,
        hgdo_execution_ms: float = 0.0,
        uio_execution_ms: float = 0.0,
    ) -> None:
        now = time.monotonic()
        if now - self.last_diagnostic_s < 0.1:
            return
        self.last_diagnostic_s = now
        status = DiagnosticStatus()
        status.name = f"WISE {self.mode} shadow {self.namespace_name}"
        status.hardware_id = "sparrow_6cam"
        status.level = DiagnosticStatus.OK if valid else DiagnosticStatus.WARN
        status.message = reason
        values = {
            "mode": self.mode,
            "valid": valid,
            "execution_ms": execution_ms,
            "hgdo_execution_ms": hgdo_execution_ms,
            "uio_execution_ms": uio_execution_ms,
            "hgdo_valid": getattr(hgdo, "valid", False),
            "uio_valid": getattr(uio, "valid", False),
            "hgdo_quality": getattr(hgdo, "quality", 0.0),
            "hgdo_saturated": getattr(hgdo, "saturated", False),
            "uio_quality": getattr(uio, "quality", 0.0),
            "uio_saturated": getattr(uio, "saturated", False),
            "observer_disagreement_m_s2": (
                math.hypot(*(
                    hgdo_estimate[index] - uio_estimate[index]
                    for index in range(2)
                ))
                if hgdo_estimate is not None and uio_estimate is not None
                else (
                    _observer_disagreement(hgdo, uio)
                    if hgdo is not None and uio is not None else float("inf")
                )
            ),
            "compensation_enabled": False,
        }
        status.values = [
            KeyValue(key=key, value=str(value))
            for key, value in values.items()
        ]
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.diagnostics_publisher.publish(message)

    def _update(self) -> None:
        aura = _aura_context(self.aura.message) if self.mode == "MOVING" else None
        if self.mode == "MOVING" and (
            not self.aura.fresh(self.maximum_input_age_s)
            or aura is None
            or aura[0] != "MOVING"
            or not aura[2]
        ):
            self._reset(reset_calibration=bool(aura and aura[0] != "MOVING"))
            self._publish_diagnostics(
                False, "AURA unavailable, invalid, or not MOVING",
            )
            return
        inputs = self._inputs()
        if inputs is None:
            disarmed = (
                self.status.message is not None
                and not _vehicle_is_armed(self.status.message)
            )
            self._reset(reset_calibration=disarmed)
            self._publish_diagnostics(False, "input unavailable, stale, or disarmed")
            return
        position, attitude, motors = inputs
        timestamp_us = int(position.timestamp_sample)
        if (
            self.last_position_timestamp_us is not None
            and timestamp_us < self.last_position_timestamp_us
        ):
            self._reset(reset_calibration=False)
            self._publish_diagnostics(False, "position timestamp reversal")
            return
        sample_is_new = timestamp_us != self.last_position_timestamp_us
        self.last_position_timestamp_us = timestamp_us
        velocity = float(position.vx), float(position.vy)
        rpy = _quaternion_to_rpy(attitude.q)
        nominal = self.dynamics.acceleration_xy_ned(
            tuple(motors),
            rpy,
            self.dt_s,
            velocity,
        )
        hgdo_started = time.perf_counter_ns()
        hgdo = self.hgdo.update(velocity, nominal, sample_is_new)
        hgdo_execution_ms = (time.perf_counter_ns() - hgdo_started) * 1e-6
        uio_started = time.perf_counter_ns()
        uio = self.uio.update(velocity, nominal, sample_is_new)
        uio_execution_ms = (time.perf_counter_ns() - uio_started) * 1e-6
        execution_ms = hgdo_execution_ms + uio_execution_ms
        valid = hgdo.valid and uio.valid
        hgdo_estimate = hgdo.disturbance_xy_m_s2
        uio_estimate = uio.disturbance_xy_m_s2
        if aura is not None:
            assert self.hgdo_calibration is not None
            assert self.uio_calibration is not None
            baseline_enabled = not aura[1]
            hgdo_estimate = self.hgdo_calibration.update(
                hgdo_estimate, baseline_enabled,
            )
            uio_estimate = self.uio_calibration.update(
                uio_estimate, baseline_enabled,
            )
        if hgdo.valid:
            self._publish_estimate(
                self.hgdo_publisher,
                hgdo_estimate,
            )
        if uio.valid:
            self._publish_estimate(
                self.uio_publisher,
                uio_estimate,
            )
        self._publish_diagnostics(
            valid,
            "shadow estimates only",
            execution_ms,
            hgdo,
            uio,
            hgdo_estimate,
            uio_estimate,
            hgdo_execution_ms,
            uio_execution_ms,
        )


def main() -> None:
    rclpy.init()
    node = WiseShadowNode()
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
