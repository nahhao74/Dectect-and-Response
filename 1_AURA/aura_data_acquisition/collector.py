from __future__ import annotations

import csv
import hashlib
import math
import os
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import rclpy
import yaml
from geometry_msgs.msg import Vector3Stamped
from px4_msgs.msg import (
    ActuatorMotors,
    BatteryStatus,
    ControlAllocatorStatus,
    OffboardControlMode,
    SensorCombined,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleAttitudeSetpoint,
    VehicleCommand,
    VehicleCommandAck,
    FailsafeFlags,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleLocalPositionSetpoint,
    VehicleStatus,
    VehicleThrustSetpoint,
    VehicleTorqueSetpoint,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from ros_gz_interfaces.msg import Entity, EntityWrench

from .collector_common import (
    absolute_topic,
    body_flu_vector_to_enu,
    body_flu_velocity_to_ned,
    command_profile_gain,
    cross_track_corrected_ned_velocity,
    enu_vector_to_body_flu,
    finite,
    load_yaml,
    mixed_xy_velocity_z_position_targets,
    moving_yaw_targets,
    ned_velocity_to_body_flu,
    normalize_namespace,
    quaternion_to_rpy,
    quaternion_to_yaw,
    smooth_step_gain,
    sparrow_visual_velocity_to_body_flu,
    vector_norm,
)
from .actuator_metrics import summarize_actuators
from .dataset_contract_v7 import (
    CAMPAIGN_PAIR_COLUMNS,
    CONTROL_IDENTITY_COLUMNS,
    RunIdentity,
    campaign_pair_fields,
    sample_identity_fields,
    validate_scenario_document,
)



PX4_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

COMMAND_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

TRAJECTORY_CONTROL_SEMANTICS = "XY_VELOCITY_Z_POSITION_HOLD_V2"
AEGIS_COMPENSATION_SAFETY_LIMIT_M_S2 = 2.5


def _validate_aegis_compensation_limit(value: float) -> float:
    if not (
        math.isfinite(value)
        and 0.0 < value <= AEGIS_COMPENSATION_SAFETY_LIMIT_M_S2
    ):
        raise ValueError(
            "AEGIS_MAX_COMPENSATION_M_S2 must be finite and in (0, 2.5]"
        )
    return value


def _file_sha256_or_unavailable(path: Path) -> str:
    if not path.is_file():
        return "UNAVAILABLE"
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _command_output_or_unavailable(command: list[str]) -> str:
    try:
        result = subprocess.run(
            command, check=True, capture_output=True, text=True, timeout=5
        )
        return (result.stdout or result.stderr).strip().splitlines()[0]
    except Exception:
        return "UNAVAILABLE"


def px4_topic(namespace: str, base: str, message_type: Any) -> str:
    version = int(getattr(message_type, "MESSAGE_VERSION", 0))
    suffix = "" if version == 0 else f"_v{version}"
    return absolute_topic(namespace, base + suffix)


@dataclass
class Latest:
    message: Any | None = None
    received_monotonic: float = 0.0

    def set(self, message: Any) -> None:
        self.message = message
        self.received_monotonic = time.monotonic()

    def fresh(self, maximum_age_s: float = 2.0) -> bool:
        return self.message is not None and (
            time.monotonic() - self.received_monotonic <= maximum_age_s
        )


def validated_aegis_acceleration(
    message: Vector3Stamped | None,
    age_s: float,
    enabled: bool,
    maximum_norm_m_s2: float,
) -> tuple[float, float, float]:
    disabled = (math.nan, math.nan, math.nan)
    if not enabled or message is None or not 0.0 <= age_s <= 0.03:
        return disabled
    x = float(message.vector.x)
    y = float(message.vector.y)
    if not all(math.isfinite(value) for value in (x, y)):
        return disabled
    if math.hypot(x, y) > maximum_norm_m_s2:
        return disabled
    return x, y, math.nan


class BufferedCsv:
    """Buffered CSV writer with schema-safe append support for resume runs."""

    def __init__(
        self,
        path: Path,
        fieldnames: list[str],
        buffer_rows: int,
        *,
        append_existing: bool = False,
    ) -> None:
        self.path = path
        self.fieldnames = fieldnames
        self.buffer_rows = max(1, int(buffer_rows))
        self._buffer: list[dict[str, Any]] = []

        existing_rows = 0
        write_header = True
        mode = "w"
        if append_existing and path.is_file() and path.stat().st_size > 0:
            with path.open("r", newline="", encoding="utf-8") as existing:
                reader = csv.reader(existing)
                header = next(reader, [])
                if header != fieldnames:
                    raise RuntimeError(
                        f"Cannot resume {path}: CSV header does not match current schema"
                    )
                existing_rows = sum(1 for _ in reader)
            mode = "a"
            write_header = False

        self._stream = path.open(mode, newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._stream, fieldnames=fieldnames)
        if write_header:
            self._writer.writeheader()
        self.total_rows = existing_rows

    def append(self, row: dict[str, Any]) -> None:
        self._buffer.append(row)
        if len(self._buffer) >= self.buffer_rows:
            self.flush()

    def flush(self) -> None:
        if self._buffer:
            self._writer.writerows(self._buffer)
            self.total_rows += len(self._buffer)
            self._buffer.clear()
        self._stream.flush()

    def close(self) -> None:
        self.flush()
        self._stream.close()


def resolve_px4_topics(
    node: Node,
    namespace: str,
    timeout_s: float,
) -> dict[str, str]:
    relative = {
        "sensor": "fmu/out/sensor_combined",
        "position": "fmu/out/vehicle_local_position",
        "attitude": "fmu/out/vehicle_attitude",
        "attitude_setpoint": "fmu/out/vehicle_attitude_setpoint",
        "local_position_setpoint": "fmu/out/vehicle_local_position_setpoint",
        "status": "fmu/out/vehicle_status",
        "ack": "fmu/out/vehicle_command_ack",
        "failsafe": "fmu/out/failsafe_flags",
        "allocator": "fmu/out/control_allocator_status",
        "actuator_motors": "fmu/out/actuator_motors",
        "thrust_setpoint": "fmu/out/vehicle_thrust_setpoint",
        "torque_setpoint": "fmu/out/vehicle_torque_setpoint",
        "battery": "fmu/out/battery_status",
    }
    deadline = time.monotonic() + timeout_s
    # vehicle_command_ack is event-driven in PX4.  On releases where its
    # uORB publisher is advertised lazily, the ROS graph does not contain the
    # topic until after the first VehicleCommand is sent.  Waiting for it here
    # would deadlock discovery because commands are only sent after the
    # collector node is constructed.  Subscribe to the contract-defined topic
    # eagerly; DDS will match it as soon as PX4 emits the first ACK.
    resolved: dict[str, str] = {
        "ack": px4_topic(
            namespace,
            relative["ack"],
            VehicleCommandAck,
        )
    }
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        names = sorted(name for name, _types in node.get_topic_names_and_types())
        for key, rel in relative.items():
            if key in resolved:
                continue
            expected = absolute_topic(namespace, rel)
            if expected in names:
                resolved[key] = expected
                continue
            versioned = [name for name in names if name.startswith(expected + "_v")]
            if versioned:
                resolved[key] = versioned[0]
        if len(resolved) == len(relative):
            return resolved
    missing = [key for key in relative if key not in resolved]
    raise RuntimeError(
        "Timed out resolving PX4 topics for namespace "
        f"{namespace}: missing {missing}"
    )


class DatasetCollector(Node):
    PHASE_WAIT_READY = "wait_ready"
    PHASE_PRESTREAM = "prestream"
    PHASE_ENTER_OFFBOARD = "enter_offboard"
    PHASE_WAIT_PREFLIGHT = "wait_preflight"
    PHASE_ARMING = "arming"
    PHASE_TAKEOFF = "takeoff"
    PHASE_SETTLE = "settle"
    PHASE_EVALUATE = "evaluate"
    PHASE_RECOVERY = "recovery"
    PHASE_RECENTER = "recenter"
    PHASE_LANDING = "landing"
    PHASE_DISARM = "disarm"
    PHASE_DONE = "done"

    def __init__(
        self,
        *,
        vehicle: str,
        vehicle_namespace: str,
        target_system: int,
        px4_instance: int,
        uxrce_dds_key: int,
        mav_sys_id: int,
        gz_partition: str,
        world_name: str,
        entity_name: str,
        split: str,
        scenario_file: Path,
        output_dir: Path,
        topics: dict[str, str],
        control_hz: float,
        command_hz: float,
        wrench_hz: float,
        state_log_hz: float,
        takeoff_altitude_m: float,
        ready_timeout_s: float,
        prestream_seconds: float,
        offboard_timeout_s: float,
        preflight_timeout_s: float,
        arm_timeout_s: float,
        takeoff_timeout_s: float,
        landing_timeout_s: float,
        disarm_timeout_s: float,
        buffer_rows: int,
        flush_period_s: float,
        require_wrench_bridge: bool,
        recenter_between_scenarios: bool,
        recenter_timeout_s: float,
        recenter_horizontal_tolerance_m: float,
        recenter_vertical_tolerance_m: float,
        recenter_speed_tolerance_m_s: float,
        operating_radius_m: float,
        hard_max_tilt_deg: float,
        soft_max_tilt_deg: float,
        hard_max_horizontal_speed_m_s: float,
        hard_max_vertical_speed_m_s: float,
        minimum_altitude_agl_m: float,
        maximum_altitude_agl_m: float,
        vibration_highpass_cutoff_hz: float,
        vibration_rms_tau_s: float,
        derivative_filter_tau_s: float,
        vibration_low_band_cutoff_hz: float,
        vibration_control_band_cutoff_hz: float,
        motor_near_upper_threshold: float,
        require_actuator_telemetry: bool,
        resume: bool = False,
    ) -> None:
        super().__init__(
            f"dataset_collector_{vehicle.lower()}",
            namespace=normalize_namespace(vehicle_namespace),
        )
        self.vehicle = vehicle.upper()
        self.vehicle_namespace = normalize_namespace(vehicle_namespace)
        self.target_system = int(target_system)
        self.px4_instance = int(px4_instance)
        self.uxrce_dds_key = int(uxrce_dds_key)
        self.mav_sys_id = int(mav_sys_id)
        self.gz_partition = gz_partition
        self.world_name = world_name
        self.entity_name = entity_name
        self.split = split
        self.spectral_mode = self.split in {"spectral_pilot", "spectral_pilot_dryrun", "spectral_development", "spectral_development_dryrun", "spectral_targeted_supplement"}
        self.scenario_file = scenario_file
        self.output_dir = output_dir
        self.control_hz = float(control_hz)
        self.command_hz = float(command_hz)
        self.wrench_hz = float(wrench_hz)
        self.state_log_hz = float(state_log_hz)
        self.takeoff_altitude_m = float(takeoff_altitude_m)
        self.ready_timeout_s = float(ready_timeout_s)
        self.prestream_seconds = float(prestream_seconds)
        self.offboard_timeout_s = float(offboard_timeout_s)
        self.preflight_timeout_s = float(preflight_timeout_s)
        self.arm_timeout_s = float(arm_timeout_s)
        self.takeoff_timeout_s = float(takeoff_timeout_s)
        self.landing_timeout_s = float(landing_timeout_s)
        self.disarm_timeout_s = float(disarm_timeout_s)
        self.flush_period_s = float(flush_period_s)
        self.require_wrench_bridge = bool(require_wrench_bridge)
        self.recenter_between_scenarios = bool(recenter_between_scenarios)
        self.recenter_timeout_s = float(recenter_timeout_s)
        self.recenter_horizontal_tolerance_m = float(recenter_horizontal_tolerance_m)
        self.recenter_vertical_tolerance_m = float(recenter_vertical_tolerance_m)
        self.recenter_speed_tolerance_m_s = float(recenter_speed_tolerance_m_s)
        self.operating_radius_m = float(operating_radius_m)
        self.hard_max_tilt_deg = float(hard_max_tilt_deg)
        self.soft_max_tilt_deg = float(soft_max_tilt_deg)
        self.hard_max_horizontal_speed_m_s = float(hard_max_horizontal_speed_m_s)
        self.hard_max_vertical_speed_m_s = float(hard_max_vertical_speed_m_s)
        self.minimum_altitude_agl_m = float(minimum_altitude_agl_m)
        self.maximum_altitude_agl_m = float(maximum_altitude_agl_m)
        self.vibration_highpass_cutoff_hz = float(vibration_highpass_cutoff_hz)
        self.vibration_rms_tau_s = float(vibration_rms_tau_s)
        self.derivative_filter_tau_s = float(derivative_filter_tau_s)
        self.vibration_low_band_cutoff_hz = float(vibration_low_band_cutoff_hz)
        self.vibration_control_band_cutoff_hz = float(vibration_control_band_cutoff_hz)
        self.motor_near_upper_threshold = float(motor_near_upper_threshold)
        self.require_actuator_telemetry = bool(require_actuator_telemetry)
        self.resume = bool(resume)
        self.aegis_compensation_enabled = (
            os.environ.get("AEGIS_ACTIVE", "0") == "1"
        )
        self.aegis_max_compensation_m_s2 = _validate_aegis_compensation_limit(
            float(os.environ.get("AEGIS_MAX_COMPENSATION_M_S2", "0.5"))
        )
        self.run_identity = RunIdentity.from_environment(
            split=self.split,
            vehicle=self.vehicle,
            px4_instance=self.px4_instance,
        )

        self.output_dir.mkdir(parents=True, exist_ok=True)
        document = load_yaml(self.scenario_file)
        if str(document.get("package", "")) not in ("", "aura_data_acquisition"):
            raise ValueError(
                f"Scenario package mismatch: {document.get('package')}"
            )
        if int(document.get("schema_version", 0)) != 1:
            raise ValueError(
                "aura_data_acquisition requires scenario schema_version == 1"
            )
        contract_errors = validate_scenario_document(document)
        if contract_errors:
            raise ValueError(
                "Scenario document violates DATASET_SCHEMA_V7: "
                + "; ".join(contract_errors[:12])
            )
        target_vehicle = document.get("target_vehicle", {})
        expected_entity = f"sparrow_6cam_{self.px4_instance}"
        expected_target = {
            "model_name": "sparrow_6cam",
            "px4_sim_model": "gz_sparrow_6cam",
            "gazebo_entity_pattern": "sparrow_6cam_<instance>",
        }
        target_mismatches = [
            f"{key}={target_vehicle.get(key)!r} expected {value!r}"
            for key, value in expected_target.items()
            if target_vehicle.get(key) != value
        ]
        if target_vehicle.get("model_parameters_modified") is not True:
            target_mismatches.append("model_parameters_modified must be true")
        if abs(float(target_vehicle.get("vehicle_mass_kg", 0.0)) - 2.3) > 1.0e-12:
            target_mismatches.append(
                "vehicle_mass_kg must equal Sparrow total dynamic mass 2.3"
            )
        if self.entity_name != expected_entity:
            target_mismatches.append(
                f"runtime entity_name={self.entity_name!r} expected {expected_entity!r}"
            )
        if target_mismatches:
            raise ValueError(
                "Sparrow 6CAM collection contract mismatch: "
                + "; ".join(target_mismatches)
            )
        self.scenario_document = document
        all_scenarios = document.get("scenarios", [])
        if not isinstance(all_scenarios, list):
            raise ValueError("scenario YAML field 'scenarios' must be a list")
        assigned_scenarios = [
            item
            for item in all_scenarios
            if str(item.get("assignment", "")).upper()
            in (self.vehicle, "OVERLAP")
        ]
        self.previously_completed_ids: set[str] = set()
        prefix = f"{split}_{self.vehicle}"
        existing_trials_path = output_dir / f"{prefix}_control.trials.csv"
        existing_manifest_path = output_dir / f"{prefix}_control.manifest.yaml"
        existing_control_path = output_dir / f"{prefix}_control.csv"
        if (
            self.resume
            and existing_control_path.is_file()
            and existing_control_path.stat().st_size > 0
        ):
            existing_manifest = (
                load_yaml(existing_manifest_path)
                if existing_manifest_path.is_file()
                else {}
            )
            existing_semantics = str(
                existing_manifest.get("trajectory_control_semantics", "")
            )
            if existing_semantics != TRAJECTORY_CONTROL_SEMANTICS:
                raise RuntimeError(
                    "Cannot resume rows collected with incompatible trajectory "
                    f"control semantics {existing_semantics or 'LEGACY_XYZ_VELOCITY'}; "
                    f"required {TRAJECTORY_CONTROL_SEMANTICS}. Start this split "
                    "again without --resume so altitude/headroom data stay homogeneous."
                )
        if self.resume and existing_trials_path.is_file():
            try:
                with existing_trials_path.open("r", newline="", encoding="utf-8") as stream:
                    reader = csv.DictReader(stream)
                    for row in reader:
                        if str(row.get("aborted", "")).strip().lower() in {"0", "false", ""}:
                            scenario_id = str(row.get("scenario_id", "")).strip()
                            if scenario_id:
                                self.previously_completed_ids.add(scenario_id)
            except Exception as exc:
                raise RuntimeError(
                    f"Cannot read resume trials file {existing_trials_path}: {exc}"
                ) from exc
        self.scenarios = [
            item
            for item in assigned_scenarios
            if str(item.get("id", "")) not in self.previously_completed_ids
        ]
        self.assigned_scenario_count_total = len(assigned_scenarios)
        if not self.scenarios and not self.resume:
            raise RuntimeError(
                f"No scenarios assigned to vehicle {self.vehicle} in {scenario_file}"
            )

        self.control_csv = BufferedCsv(
            output_dir / f"{prefix}_control.csv",
            [
                "wall_time_s",
                "dataset_schema_version",
                "flight_id",
                "session_id",
                "boot_id",
                "source_vehicle",
                "record_time_s",
                "scenario_id",
                "group",
                "scenario_seed",
                "reference_seed",
                "disturbance_seed",
                "vehicle_parameter_seed",
                "campaign_id",
                "pair_id",
                "condition_id",
                "counterfactual_role",
                "repeat_index",
                "disturbance_axis",
                "force_level_n",
                "mission_role",
                "paired_reference_seed",
                "candidate_hash",
                "solver_version",
                "runtime_mode_spec_version",
                "failsafe_policy_version",
                "solve_frame",
                "solve_frame_semantics",
                "severity",
                "sample_weight",
                "tracking_expectation",
                "control_mode",
                "disturbance_class",
                "supervisor_expected_mode",
                "tuning_eligible",
                "capability_probe_active",
                "phase",
                "phase_time_s",
                "vehicle",
                "namespace",
                "px4_timestamp_us",
                "position_timestamp_sample_us",
                "attitude_timestamp_sample_us",
                "position_xy_valid",
                "position_v_xy_valid",
                "position_xy_reset_counter",
                "velocity_xy_reset_counter",
                "attitude_quaternion_reset_counter",
                "vx_ref_body_flu_m_s",
                "vy_ref_body_flu_m_s",
                "vz_ref_body_flu_m_s",
                "yaw_rate_ref_body_flu_rad_s",
                "vx_ref_ned_m_s",
                "vy_ref_ned_m_s",
                "vz_ref_ned_m_s",
                "yaw_rate_ref_ned_rad_s",
                "vx_m_s",
                "vy_m_s",
                "vz_m_s",
                "x_m",
                "y_m",
                "z_m",
                "position_hold_error_body_x_m",
                "position_hold_error_body_y_m",
                "position_hold_error_horizontal_m",
                "position_hold_error_vertical_m",
                "roll_rad",
                "pitch_rad",
                "yaw_rad",
                "force_enu_x_n",
                "force_enu_y_n",
                "force_enu_z_n",
                "force_magnitude_n",
                "torque_enu_x_nm",
                "torque_enu_y_nm",
                "torque_enu_z_nm",
                "torque_magnitude_nm",
                "injected_force_body_x_n",
                "injected_force_body_y_n",
                "injected_force_body_z_n",
                "injected_torque_body_x_nm",
                "injected_torque_body_y_nm",
                "injected_torque_body_z_nm",
                "command_profile_gain",
                "command_profile_gain_vx",
                "command_profile_gain_vy",
                "command_profile_gain_vz",
                "command_profile_gain_yaw",
                "disturbance_envelope_gain",
                "vx_meas_body_flu_m_s",
                "vy_meas_body_flu_m_s",
                "vz_meas_body_flu_m_s",
                "yaw_rate_meas_body_flu_rad_s",
                "velocity_error_body_x_m_s",
                "velocity_error_body_y_m_s",
                "velocity_error_body_z_m_s",
                "yaw_rate_error_body_flu_rad_s",
                "velocity_error_rate_body_x_m_s2",
                "velocity_error_rate_body_y_m_s2",
                "horizontal_speed_ref_m_s",
                "horizontal_speed_meas_m_s",
                "command_accel_body_x_m_s2",
                "command_accel_body_y_m_s2",
                "command_accel_body_z_m_s2",
                "command_yaw_accel_body_flu_rad_s2",
                "command_jerk_body_x_m_s3",
                "command_jerk_body_y_m_s3",
                "command_age_s",
                "reference_transition_active",
                "measured_accel_body_x_m_s2",
                "measured_accel_body_y_m_s2",
                "measured_accel_body_z_m_s2",
                "measured_yaw_accel_body_flu_rad_s2",
                "accel_tracking_residual_body_x_m_s2",
                "accel_tracking_residual_body_y_m_s2",
                "accel_tracking_residual_body_z_m_s2",
                "yaw_accel_tracking_residual_body_flu_rad_s2",
                "residual_rate_body_x_m_s3",
                "residual_rate_body_y_m_s3",
                "imu_vibration_accel_rms_m_s2",
                "imu_vibration_gyro_rms_rad_s",
                "imu_low_band_accel_rms_m_s2",
                "imu_control_band_accel_rms_m_s2",
                "imu_high_band_accel_rms_m_s2",
                "actuator_telemetry_fresh",
                "thrust_setpoint_achieved",
                "torque_setpoint_achieved",
                "unallocated_thrust_x",
                "unallocated_thrust_y",
                "unallocated_thrust_z",
                "unallocated_thrust_norm",
                "unallocated_torque_x",
                "unallocated_torque_y",
                "unallocated_torque_z",
                "unallocated_torque_norm",
                "allocator_dynamic_saturation_count",
                "allocator_hard_saturation_count",
                "allocator_any_saturation",
                "allocator_hard_saturation",
                "motor_valid_count",
                "motor_command_min",
                "motor_command_max",
                "motor_command_mean",
                "motor_headroom_min",
                "motor_headroom_mean",
                "motor_near_upper_count",
                "actuator_motors_timestamp_sample_us",
                "motor_command_0",
                "motor_command_1",
                "motor_command_2",
                "motor_command_3",
                "motor_command_4",
                "motor_command_5",
                "motor_command_6",
                "motor_command_7",
                "motor_command_8",
                "motor_command_9",
                "motor_command_10",
                "motor_command_11",
                "vehicle_attitude_setpoint_timestamp_us",
                "vehicle_attitude_setpoint_roll_rad",
                "vehicle_attitude_setpoint_pitch_rad",
                "vehicle_attitude_setpoint_yaw_rad",
                "vehicle_attitude_error_roll_rad",
                "vehicle_attitude_error_pitch_rad",
                "vehicle_attitude_setpoint_thrust_body_x",
                "vehicle_attitude_setpoint_thrust_body_y",
                "vehicle_attitude_setpoint_thrust_body_z",
                "vehicle_local_position_setpoint_timestamp_us",
                "vehicle_local_position_setpoint_accel_body_x_m_s2",
                "vehicle_local_position_setpoint_accel_body_y_m_s2",
                "vehicle_local_position_setpoint_accel_body_z_m_s2",
                "vehicle_local_position_setpoint_thrust_body_x",
                "vehicle_local_position_setpoint_thrust_body_y",
                "vehicle_local_position_setpoint_thrust_body_z",
                "vehicle_thrust_setpoint_timestamp_sample_us",
                "vehicle_thrust_setpoint_x",
                "vehicle_thrust_setpoint_y",
                "vehicle_thrust_setpoint_z",
                "vehicle_thrust_setpoint_norm",
                "vehicle_torque_setpoint_x",
                "vehicle_torque_setpoint_y",
                "vehicle_torque_setpoint_z",
                "vehicle_torque_setpoint_norm",
                "battery_connected",
                "battery_voltage_v",
                "battery_current_a",
                "battery_remaining",
                "capability_limit_reached",
                "capability_limit_code",
                "capability_limit_force_n",
                "capability_limit_motor_headroom",
                "capability_limit_tracking_error",
                "topk_feature_valid",
                "arming_state",
                "nav_state",
            ],
            buffer_rows,
            append_existing=self.resume,
        )
        legacy_imu_fields = [
                "wall_time_s",
                *CONTROL_IDENTITY_COLUMNS,
                *CAMPAIGN_PAIR_COLUMNS,
                "record_time_s",
                "phase",
                "vehicle",
                "namespace",
                "timestamp_us",
                "timestamp_sample_us",
                "gyro_x_rad_s",
                "gyro_y_rad_s",
                "gyro_z_rad_s",
                "accel_x_m_s2",
                "accel_y_m_s2",
                "accel_z_m_s2",
        ]
        native_imu_fields = [
            "dataset_schema_version",
            "imu_schema_version",
            "split",
            "flight_id",
            "session_id",
            "boot_id",
            "source_vehicle",
            "scenario_id",
            "pair_id",
            "scenario_role",
            "sample_index",
            "phase",
            "record_time_s",
            "px4_sensor_timestamp_us",
            "px4_sample_timestamp_us",
            "px4_accelerometer_sample_timestamp_us",
            "host_monotonic_time_ns",
            "host_receipt_time_ns",
            "accelerometer_x_m_s2",
            "accelerometer_y_m_s2",
            "accelerometer_z_m_s2",
            "gyro_x_rad_s",
            "gyro_y_rad_s",
            "gyro_z_rad_s",
            "accelerometer_integral_dt_us",
            "gyro_integral_dt_us",
            "accelerometer_timestamp_relative_us",
            "accelerometer_clipping_count",
            "gyro_clipping_count",
            "accelerometer_clipping_mask",
            "gyro_clipping_mask",
            "sensor_error_count",
            "device_id",
            "finite_flag",
        ]
        self.imu_csv = BufferedCsv(
            output_dir / (
                f"{prefix}_imu_native.csv" if self.spectral_mode
                else f"{prefix}_control.imu.csv"
            ),
            native_imu_fields if self.spectral_mode else legacy_imu_fields,
            buffer_rows,
            append_existing=self.resume,
        )
        self._native_imu_sample_index = self.imu_csv.total_rows
        self.state_csv = BufferedCsv(
            output_dir / f"{prefix}_control.state.csv",
            [
                "wall_time_s",
                *CONTROL_IDENTITY_COLUMNS,
                *CAMPAIGN_PAIR_COLUMNS,
                "record_time_s",
                "phase",
                "vehicle",
                "namespace",
                "timestamp_us",
                "x_m",
                "y_m",
                "z_m",
                "vx_m_s",
                "vy_m_s",
                "vz_m_s",
                "roll_rad",
                "pitch_rad",
                "heading_rad",
                "arming_state",
                "nav_state",
            ],
            buffer_rows,
            append_existing=self.resume,
        )
        self.event_csv = BufferedCsv(
            output_dir / f"{prefix}_control.events.csv",
            [
                "wall_time_s",
                "record_time_s",
                "scenario_id",
                "event",
                "phase",
                "detail",
            ],
            100,
            append_existing=self.resume,
        )
        self.trials_csv = BufferedCsv(
            output_dir / f"{prefix}_control.trials.csv",
            [
                *CONTROL_IDENTITY_COLUMNS,
                *CAMPAIGN_PAIR_COLUMNS,
                "group",
                "scenario_seed",
                "severity",
                "sample_weight",
                "tracking_expectation",
                "control_mode",
                "disturbance_class",
                "supervisor_expected_mode",
                "tuning_eligible",
                "capability_limit_reached",
                "capability_limit_code",
                "capability_limit_force_n",
                "capability_limit_motor_headroom",
                "capability_limit_tracking_error",
                "vehicle",
                "assignment",
                "start_record_time_s",
                "end_record_time_s",
                "duration_s",
                "control_rows",
                "imu_rows",
                "state_rows",
                "aborted",
                "abort_reason",
            ],
            10,
            append_existing=self.resume,
        )

        self.latest_sensor = Latest()
        self.latest_position = Latest()
        self.latest_attitude = Latest()
        self.latest_attitude_setpoint = Latest()
        self.latest_local_position_setpoint = Latest()
        self.latest_status = Latest()
        self.latest_ack = Latest()
        self.latest_failsafe = Latest()
        self.latest_land_detected = Latest()
        self.latest_allocator = Latest()
        self.latest_actuator_motors = Latest()
        self.latest_thrust_setpoint = Latest()
        self.latest_torque_setpoint = Latest()
        self.latest_battery = Latest()
        self.latest_aegis_compensation = Latest()
        self.command_ack_history: list[dict[str, int | float]] = []
        self.last_command_ack: dict[int, dict[str, int | float]] = {}

        self.sensor_subscription = self.create_subscription(
            SensorCombined,
            topics["sensor"],
            self._sensor_callback,
            PX4_QOS,
        )
        self.position_subscription = self.create_subscription(
            VehicleLocalPosition,
            topics["position"],
            self._position_callback,
            PX4_QOS,
        )
        self.attitude_subscription = self.create_subscription(
            VehicleAttitude,
            topics["attitude"],
            self._attitude_callback,
            PX4_QOS,
        )
        self.attitude_setpoint_subscription = self.create_subscription(
            VehicleAttitudeSetpoint,
            topics["attitude_setpoint"],
            self._attitude_setpoint_callback,
            PX4_QOS,
        )
        self.local_position_setpoint_subscription = self.create_subscription(
            VehicleLocalPositionSetpoint,
            topics["local_position_setpoint"],
            self._local_position_setpoint_callback,
            PX4_QOS,
        )
        self.status_subscription = self.create_subscription(
            VehicleStatus,
            topics["status"],
            self._status_callback,
            PX4_QOS,
        )
        self.ack_subscription = self.create_subscription(
            VehicleCommandAck,
            topics["ack"],
            self._ack_callback,
            PX4_QOS,
        )
        self.failsafe_subscription = self.create_subscription(
            FailsafeFlags,
            topics["failsafe"],
            self._failsafe_callback,
            PX4_QOS,
        )
        self.land_detected_subscription = self.create_subscription(
            VehicleLandDetected,
            px4_topic(
                self.vehicle_namespace,
                "fmu/out/vehicle_land_detected",
                VehicleLandDetected,
            ),
            self._land_detected_callback,
            PX4_QOS,
        )
        self.allocator_subscription = self.create_subscription(
            ControlAllocatorStatus, topics["allocator"], self._allocator_callback, PX4_QOS
        )
        self.actuator_motors_subscription = self.create_subscription(
            ActuatorMotors, topics["actuator_motors"], self._actuator_motors_callback, PX4_QOS
        )
        self.thrust_setpoint_subscription = self.create_subscription(
            VehicleThrustSetpoint, topics["thrust_setpoint"], self._thrust_setpoint_callback, PX4_QOS
        )
        self.torque_setpoint_subscription = self.create_subscription(
            VehicleTorqueSetpoint, topics["torque_setpoint"], self._torque_setpoint_callback, PX4_QOS
        )
        self.battery_subscription = self.create_subscription(
            BatteryStatus, topics["battery"], self._battery_callback, PX4_QOS
        )

        self.offboard_publisher = self.create_publisher(
            OffboardControlMode,
            px4_topic(self.vehicle_namespace, "fmu/in/offboard_control_mode", OffboardControlMode),
            COMMAND_QOS,
        )
        self.trajectory_publisher = self.create_publisher(
            TrajectorySetpoint,
            px4_topic(self.vehicle_namespace, "fmu/in/trajectory_setpoint", TrajectorySetpoint),
            COMMAND_QOS,
        )
        self.command_publisher = self.create_publisher(
            VehicleCommand,
            px4_topic(self.vehicle_namespace, "fmu/in/vehicle_command", VehicleCommand),
            COMMAND_QOS,
        )
        self.aegis_compensation_subscription = None
        if self.aegis_compensation_enabled:
            self.aegis_compensation_subscription = self.create_subscription(
                Vector3Stamped,
                absolute_topic(
                    self.vehicle_namespace,
                    "aegis/compensation_shadow_ned",
                ),
                self._aegis_compensation_callback,
                10,
            )
        self.wrench_publisher = self.create_publisher(
            EntityWrench,
            f"/world/{self.world_name}/wrench",
            20,
        )

        self.phase = self.PHASE_WAIT_READY
        self.phase_started = time.monotonic()
        self.node_started = self.phase_started
        self.recording_started: float | None = None
        self.scenario_index = -1
        self.current_scenario: dict[str, Any] | None = None
        self.trial_started_record_time = 0.0
        self.trial_row_counts = {"control": 0, "imu": 0, "state": 0}
        self.completed_trials = len(self.previously_completed_ids)
        self.soft_aborted_trials = 0
        self._trial_soft_aborted = False
        self._trial_soft_abort_reason = ""
        self.aborted = False
        self.abort_reason = ""
        self.exit_code = 0
        self._tick = 0
        self._last_vehicle_command = 0.0
        self._last_flush = time.monotonic()
        self._last_wrench = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._last_wrench_body = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._last_disturbance_gain = 0.0
        self._last_command_gain = 0.0
        self._last_command_gains = (0.0, 0.0, 0.0, 0.0)
        self._takeoff_origin: tuple[float, float, float, float] | None = None
        self._prestream_publish_count = 0
        self._last_readiness_log = 0.0
        self._landing_command_sent = False
        self._landing_started = 0.0
        self._disarm_started = 0.0
        self._last_sensor_timestamp_us: int | None = None
        self._last_sensor_sample_us: int | None = None
        expected_timestamp_domain = os.environ.get(
            "AURA_EXPECTED_TIMESTAMP_DOMAIN", ""
        ).strip().lower()
        if expected_timestamp_domain not in {"", "boot", "epoch"}:
            raise ValueError(
                "AURA_EXPECTED_TIMESTAMP_DOMAIN must be boot, epoch, or empty"
            )
        self._expected_timestamp_domain: str | None = (
            expected_timestamp_domain or None
        )
        self._sensor_timestamp_domain: str | None = self._expected_timestamp_domain
        self._sensor_timestamp_stats: dict[str, int] = {
            "accepted": 0,
            "rejected_total": 0,
            "zero_or_negative": 0,
            "mixed_message_domain": 0,
            "unexpected_domain": 0,
            "timestamp_backward": 0,
            "sample_non_increasing": 0,
            "large_gap_resets": 0,
        }
        self._sensor_gap_reset_us = 500_000
        self._imu_accel_lowpass = [0.0, 0.0, 0.0]
        self._imu_gyro_lowpass = [0.0, 0.0, 0.0]
        self._imu_accel_baseline = [0.0, 0.0, 0.0]
        self._imu_accel_low_band_lp = [0.0, 0.0, 0.0]
        self._imu_accel_control_band_lp = [0.0, 0.0, 0.0]
        self._imu_low_band_energy = 0.0
        self._imu_control_band_energy = 0.0
        self._imu_high_band_energy = 0.0
        self._imu_low_band_rms = 0.0
        self._imu_control_band_rms = 0.0
        self._imu_high_band_rms = 0.0
        self._imu_accel_hp_energy = 0.0
        self._imu_gyro_hp_energy = 0.0
        self._vibration_accel_rms = 0.0
        self._vibration_gyro_rms = 0.0
        self._latest_yaw_rate_flu = 0.0
        self._latest_yaw_accel_flu = 0.0
        self._last_yaw_rate_sample = 0.0
        self._last_feature_update_monotonic: float | None = None
        self._last_position_timestamp_us: int | None = None
        self._position_timestamp_domain: str | None = self._expected_timestamp_domain
        self._position_timestamp_stats: dict[str, int] = {
            "accepted": 0,
            "rejected_total": 0,
            "zero_or_negative": 0,
            "unexpected_domain": 0,
            "timestamp_non_increasing": 0,
            "large_gap_resets": 0,
        }
        self._position_gap_reset_us = 500_000
        self._timestamp_reject_log_limit = 10
        self._last_measured_body_velocity = (0.0, 0.0, 0.0)
        self._measured_body_accel = (0.0, 0.0, 0.0)
        self._last_command_feature_time: float | None = None
        self._last_command_body = (0.0, 0.0, 0.0, 0.0)
        self._command_body_accel = (0.0, 0.0, 0.0, 0.0)
        self._last_command_accel = (0.0, 0.0, 0.0, 0.0)
        self._command_body_jerk = (0.0, 0.0, 0.0, 0.0)
        self._last_significant_command_change_monotonic = time.monotonic()
        self._last_residual_update_monotonic: float | None = None
        self._last_residual_xy = (0.0, 0.0)
        self._residual_rate_xy = (0.0, 0.0)
        self._topk_feature_valid = False
        self._scenario_hold_origin: tuple[float, float, float, float] | None = None
        self._last_error_update_monotonic: float | None = None
        self._last_velocity_error = (0.0, 0.0)
        self._velocity_error_rate = (0.0, 0.0)
        self._capability_condition_started: dict[str, float | None] = {
            "position": None, "velocity": None, "allocator": None, "headroom": None
        }
        self._capability_limit_reached = False
        self._capability_limit_code = 0
        self._capability_limit_reason = ""
        self._capability_limit_force_n = 0.0
        self._capability_limit_motor_headroom = 1.0
        self._capability_limit_tracking_error = 0.0

        manifest = {
            "package": "aura_data_acquisition",
            "dataset_schema_version": self.run_identity.dataset_schema_version,
            "trajectory_control_semantics": TRAJECTORY_CONTROL_SEMANTICS,
            "run_identity": self.run_identity.as_dict(),
            "split": self.split,
            "vehicle": self.vehicle,
            "namespace": self.vehicle_namespace,
            "ros_domain_id": int(os.environ.get("ROS_DOMAIN_ID", "41")),
            "agent_port": int(os.environ.get("PX4_UXRCE_DDS_PORT", "8888")),
            "px4_instance": self.px4_instance,
            "uxrce_dds_key": self.uxrce_dds_key,
            "mav_sys_id": self.mav_sys_id,
            "target_system": self.target_system,
            "gz_partition": self.gz_partition,
            "world_name": self.world_name,
            "entity_name": self.entity_name,
            "expected_timestamp_domain": self._expected_timestamp_domain,
            "coordinate_frame_contract": os.environ.get(
                "AURA_COORDINATE_FRAME_CONTRACT", "UNAVAILABLE"
            ),
            "payload_mass_kg": os.environ.get("AURA_PAYLOAD_MASS_KG", "UNAVAILABLE"),
            "sensor_calibration_policy": os.environ.get(
                "AURA_SENSOR_CALIBRATION_POLICY", "UNAVAILABLE"
            ),
            "scenario_file": str(self.scenario_file),
            "frozen_environment_identity": {
                "px4_commit": _command_output_or_unavailable(
                    [
                        "git", "-C",
                        os.environ.get("PX4_AUTOPILOT_DIR", str(Path.home() / "PX4-Autopilot")),
                        "rev-parse", "HEAD",
                    ]
                ),
                "px4_version": _command_output_or_unavailable(
                    [
                        "git", "-C",
                        os.environ.get("PX4_AUTOPILOT_DIR", str(Path.home() / "PX4-Autopilot")),
                        "describe", "--always", "--dirty",
                    ]
                ),
                "ros_distribution": os.environ.get("ROS_DISTRO", "UNAVAILABLE"),
                "gazebo_version": _command_output_or_unavailable(["gz", "sim", "--versions"]),
                "px4_binary_sha256": _file_sha256_or_unavailable(
                    Path(os.environ.get("PX4_AUTOPILOT_DIR", str(Path.home() / "PX4-Autopilot")))
                    / "build/px4_sitl_default/bin/px4"
                ),
                "vehicle_model_sdf_sha256": _file_sha256_or_unavailable(
                    Path(os.environ.get("AURA_VEHICLE_MODEL_SDF", ""))
                ),
                "airframe_px4_autostart": 4013,
                "controller_parameter_override_path": os.environ.get(
                    "AURA_PX4_PARAMETER_OVERRIDE_PATH", "UNAVAILABLE"
                ),
                "controller_parameter_override_sha256": _file_sha256_or_unavailable(
                    Path(os.environ.get("AURA_PX4_PARAMETER_OVERRIDE_PATH", ""))
                ),
                "px4_parameter_snapshot_path": os.environ.get(
                    "AURA_PX4_PARAMETER_SNAPSHOT_PATH", "UNAVAILABLE"
                ),
                "px4_parameter_snapshot_sha256": _file_sha256_or_unavailable(
                    Path(os.environ.get("AURA_PX4_PARAMETER_SNAPSHOT_PATH", ""))
                ),
                "scenario_yaml_sha256": _file_sha256_or_unavailable(self.scenario_file),
                "collector_module_sha256": _file_sha256_or_unavailable(Path(__file__)),
                "collector_package_version": str(document.get("dataset_version", "UNAVAILABLE")),
            },
            "scenario_schema_version": int(document.get("schema_version", 0)),
            "dataset_version": str(document.get("dataset_version", "")),
            "target_vehicle": document.get("target_vehicle", {}),
            "velocity_envelope_body_flu": document.get("velocity_envelope_body_flu", {}),
            "disturbance_envelope": document.get("disturbance_envelope", {}),
            "resolved_topics": topics,
            "record_wait_ready": False,
            "aegis_compensation": {
                "enabled": self.aegis_compensation_enabled,
                "mode": "HOVER_ONLY",
                "source_topic": absolute_topic(
                    self.vehicle_namespace,
                    "aegis/compensation_shadow_ned",
                ),
                "stale_limit_s": 0.03,
                "maximum_norm_m_s2": self.aegis_max_compensation_m_s2,
            },
            "rates": {
                "control_hz": self.control_hz,
                "command_hz": self.command_hz,
                "wrench_hz": self.wrench_hz,
                "state_log_hz": self.state_log_hz,
            },
            "native_imu_stream": {
                "enabled": self.spectral_mode,
                "schema_version": "SPARROW_NATIVE_IMU_SCHEMA_V1" if self.spectral_mode else "LEGACY_IMU_AUX_V7",
                "write_location": "SensorCombined callback",
                "resampled_at_control_rate": False,
                "field_sources": {
                    "px4_sensor_timestamp_us": "SensorCombined.timestamp (gyro timestamp)",
                    "px4_sample_timestamp_us": "SensorCombined.timestamp (gyro sample timestamp)",
                    "px4_accelerometer_sample_timestamp_us": "timestamp + accelerometer_timestamp_relative",
                    "accelerometer_integral_dt_us": "SensorCombined.accelerometer_integral_dt",
                    "gyro_integral_dt_us": "SensorCombined.gyro_integral_dt",
                    "accelerometer_clipping_count": "bit count of SensorCombined.accelerometer_clipping mask",
                    "gyro_clipping_count": "bit count of SensorCombined.gyro_clipping mask",
                    "sensor_error_count": "UNAVAILABLE_IN_MESSAGE_VERSION",
                    "device_id": "UNAVAILABLE_IN_MESSAGE_VERSION",
                },
            },
            "takeoff_state_machine": {
                "takeoff_altitude_m": self.takeoff_altitude_m,
                "prestream_seconds": self.prestream_seconds,
                "offboard_timeout_s": self.offboard_timeout_s,
                "preflight_timeout_s": self.preflight_timeout_s,
                "arm_timeout_s": self.arm_timeout_s,
                "takeoff_timeout_s": self.takeoff_timeout_s,
                "landing_timeout_s": self.landing_timeout_s,
                "disarm_timeout_s": self.disarm_timeout_s,
            },
            "recenter": {
                "enabled": self.recenter_between_scenarios,
                "timeout_s": self.recenter_timeout_s,
                "horizontal_tolerance_m": self.recenter_horizontal_tolerance_m,
                "vertical_tolerance_m": self.recenter_vertical_tolerance_m,
                "speed_tolerance_m_s": self.recenter_speed_tolerance_m_s,
                "operating_radius_m": self.operating_radius_m,
            },
            "safety": {
                "hard_max_tilt_deg": self.hard_max_tilt_deg,
                "soft_max_tilt_deg": self.soft_max_tilt_deg,
                "hard_max_horizontal_speed_m_s": self.hard_max_horizontal_speed_m_s,
                "hard_max_vertical_speed_m_s": self.hard_max_vertical_speed_m_s,
                "minimum_altitude_agl_m": self.minimum_altitude_agl_m,
                "maximum_altitude_agl_m": self.maximum_altitude_agl_m,
            },
            "topk_features": {
                "runtime_observable_only": True,
                "vibration_highpass_cutoff_hz": self.vibration_highpass_cutoff_hz,
                "vibration_low_band_cutoff_hz": self.vibration_low_band_cutoff_hz,
                "vibration_control_band_cutoff_hz": self.vibration_control_band_cutoff_hz,
                "vibration_rms_tau_s": self.vibration_rms_tau_s,
                "derivative_filter_tau_s": self.derivative_filter_tau_s,
                "motor_near_upper_threshold": self.motor_near_upper_threshold,
                "require_actuator_telemetry": self.require_actuator_telemetry,
                "note": "Injected wrench columns are offline audit labels and must not be runtime model inputs.",
            },
        }
        manifest_text = yaml.safe_dump(manifest, sort_keys=False)
        (output_dir / f"{prefix}_control.manifest.yaml").write_text(
            manifest_text, encoding="utf-8"
        )
        # Preserve immutable environment evidence for every resume flight.
        # The stable control.manifest path remains for backward compatibility.
        (output_dir / f"{prefix}_{self.run_identity.flight_id}.manifest.yaml").write_text(
            manifest_text, encoding="utf-8"
        )

        self.timer = self.create_timer(1.0 / self.control_hz, self._timer_callback)
        self.wrench_timer = self.create_timer(
            1.0 / self.wrench_hz,
            self._wrench_timer_callback,
        )
        self.get_logger().info(
            f"Collector ready vehicle={self.vehicle} namespace={self.vehicle_namespace} "
            f"scenarios={len(self.scenarios)} world={self.world_name}"
        )

    def _timestamp_us(self) -> int:
        return int(self.get_clock().now().nanoseconds // 1000)

    @staticmethod
    def _timestamp_domain(timestamp_us: int) -> str:
        """Classify PX4 timestamps without converting either time base.

        PX4 boot-relative microseconds are normally far below 10^12, while
        Unix epoch microseconds are above 10^12.  A collector run must use one
        stable domain per stream.  Mixed domains are quarantined before they
        can update Latest(), filters, or CSV files.
        """
        return "epoch" if int(timestamp_us) >= 1_000_000_000_000 else "boot"

    def _record_timestamp_rejection(
        self,
        stream: str,
        reason: str,
        detail: str,
    ) -> None:
        if stream == "sensor":
            stats = self._sensor_timestamp_stats
        elif stream == "position":
            stats = self._position_timestamp_stats
        else:
            raise ValueError(f"Unknown timestamp stream: {stream}")

        stats["rejected_total"] += 1
        stats[reason] = stats.get(reason, 0) + 1
        count = stats["rejected_total"]
        if count <= self._timestamp_reject_log_limit or count % 100 == 0:
            self.get_logger().error(
                f"Reject {stream} message timestamp reason={reason} "
                f"count={count} {detail}"
            )

    def _record_time(self) -> float:
        if self.recording_started is None:
            return 0.0
        return max(0.0, time.monotonic() - self.recording_started)

    def _phase_time(self) -> float:
        return max(0.0, time.monotonic() - self.phase_started)

    def _position_callback(self, message: VehicleLocalPosition) -> None:
        timestamp_us = int(getattr(message, "timestamp", 0))
        if timestamp_us <= 0:
            self._record_timestamp_rejection(
                "position",
                "zero_or_negative",
                f"timestamp={timestamp_us}",
            )
            return

        incoming_domain = self._timestamp_domain(timestamp_us)
        if self._position_timestamp_domain is None:
            self._position_timestamp_domain = incoming_domain
        elif incoming_domain != self._position_timestamp_domain:
            self._record_timestamp_rejection(
                "position",
                "unexpected_domain",
                f"expected={self._position_timestamp_domain} "
                f"received={incoming_domain} timestamp={timestamp_us}",
            )
            return

        previous_timestamp_us = self._last_position_timestamp_us
        if (
            previous_timestamp_us is not None
            and timestamp_us <= previous_timestamp_us
        ):
            self._record_timestamp_rejection(
                "position",
                "timestamp_non_increasing",
                f"previous={previous_timestamp_us} current={timestamp_us} "
                f"delta_us={timestamp_us - previous_timestamp_us}",
            )
            return

        yaw = float(getattr(message, "heading", math.nan))
        if not math.isfinite(yaw):
            yaw = self._yaw()
        body_velocity = ned_velocity_to_body_flu(
            float(message.vx), float(message.vy), float(message.vz), yaw
        )

        if previous_timestamp_us is not None:
            delta_us = timestamp_us - previous_timestamp_us
            if delta_us > self._position_gap_reset_us:
                # Accept the new state but do not differentiate across a long
                # missing-data interval.  The next normal sample rebuilds the
                # acceleration feature from a clean baseline.
                self._position_timestamp_stats["large_gap_resets"] += 1
                self._measured_body_accel = (0.0, 0.0, 0.0)
            else:
                dt = delta_us / 1.0e6
                dt = min(max(dt, 1.0e-3), 0.2)
                raw = tuple(
                    (
                        body_velocity[index]
                        - self._last_measured_body_velocity[index]
                    )
                    / dt
                    for index in range(3)
                )
                alpha = math.exp(
                    -dt / max(self.derivative_filter_tau_s, 1.0e-3)
                )
                self._measured_body_accel = tuple(
                    alpha * self._measured_body_accel[index]
                    + (1.0 - alpha) * raw[index]
                    for index in range(3)
                )

        # Only a validated, monotonic message can replace the latest state.
        self.latest_position.set(message)
        self._last_measured_body_velocity = body_velocity
        self._last_position_timestamp_us = timestamp_us
        self._position_timestamp_stats["accepted"] += 1

    def _attitude_callback(self, message: VehicleAttitude) -> None:
        self.latest_attitude.set(message)

    def _attitude_setpoint_callback(
        self,
        message: VehicleAttitudeSetpoint,
    ) -> None:
        self.latest_attitude_setpoint.set(message)

    def _local_position_setpoint_callback(
        self,
        message: VehicleLocalPositionSetpoint,
    ) -> None:
        self.latest_local_position_setpoint.set(message)

    def _status_callback(self, message: VehicleStatus) -> None:
        self.latest_status.set(message)

    def _ack_callback(self, message: VehicleCommandAck) -> None:
        self.latest_ack.set(message)
        record = {
            "wall_time_s": time.time(),
            "command": int(message.command),
            "result": int(message.result),
            "result_param1": int(message.result_param1),
            "result_param2": int(message.result_param2),
            "target_system": int(message.target_system),
            "target_component": int(message.target_component),
        }
        self.command_ack_history.append(record)
        self.last_command_ack[int(message.command)] = record
        self.get_logger().info(
            "vehicle_command_ack "
            f"command={int(message.command)} result={int(message.result)} "
            f"result_param1={int(message.result_param1)} "
            f"result_param2={int(message.result_param2)} "
            f"target_system={int(message.target_system)}"
        )

    def _failsafe_callback(self, message: FailsafeFlags) -> None:
        self.latest_failsafe.set(message)

    def _land_detected_callback(self, message: VehicleLandDetected) -> None:
        self.latest_land_detected.set(message)

    def _allocator_callback(self, message: ControlAllocatorStatus) -> None:
        self.latest_allocator.set(message)

    def _actuator_motors_callback(self, message: ActuatorMotors) -> None:
        self.latest_actuator_motors.set(message)

    def _thrust_setpoint_callback(self, message: VehicleThrustSetpoint) -> None:
        self.latest_thrust_setpoint.set(message)

    def _torque_setpoint_callback(self, message: VehicleTorqueSetpoint) -> None:
        self.latest_torque_setpoint.set(message)

    def _battery_callback(self, message: BatteryStatus) -> None:
        self.latest_battery.set(message)

    def _aegis_compensation_callback(
        self,
        message: Vector3Stamped,
    ) -> None:
        self.latest_aegis_compensation.set(message)

    def _sensor_callback(self, message: SensorCombined) -> None:
        # Capture host clocks at callback entry.  These are receipt evidence,
        # not reconstructed later from the 50 Hz control timer.
        host_monotonic_time_ns = time.monotonic_ns()
        host_receipt_time_ns = time.time_ns()
        timestamp_us = int(getattr(message, "timestamp", 0))
        sample_us = int(getattr(message, "timestamp_sample", timestamp_us))

        if timestamp_us <= 0 or sample_us <= 0:
            self._record_timestamp_rejection(
                "sensor",
                "zero_or_negative",
                f"timestamp={timestamp_us} sample={sample_us}",
            )
            return

        timestamp_domain = self._timestamp_domain(timestamp_us)
        sample_domain = self._timestamp_domain(sample_us)
        if timestamp_domain != sample_domain:
            self._record_timestamp_rejection(
                "sensor",
                "mixed_message_domain",
                f"timestamp_domain={timestamp_domain} "
                f"sample_domain={sample_domain} "
                f"timestamp={timestamp_us} sample={sample_us}",
            )
            return

        if self._sensor_timestamp_domain is None:
            self._sensor_timestamp_domain = sample_domain
        elif sample_domain != self._sensor_timestamp_domain:
            self._record_timestamp_rejection(
                "sensor",
                "unexpected_domain",
                f"expected={self._sensor_timestamp_domain} "
                f"received={sample_domain} "
                f"timestamp={timestamp_us} sample={sample_us}",
            )
            return

        previous_timestamp_us = self._last_sensor_timestamp_us
        previous_sample_us = self._last_sensor_sample_us

        # Raw timestamp duplicates are allowed by the dataset checker because
        # publication time may repeat.  Backward values are never allowed.
        if (
            previous_timestamp_us is not None
            and timestamp_us < previous_timestamp_us
        ):
            self._record_timestamp_rejection(
                "sensor",
                "timestamp_backward",
                f"previous={previous_timestamp_us} current={timestamp_us} "
                f"delta_us={timestamp_us - previous_timestamp_us}",
            )
            return

        # Sample timestamps must be strictly increasing.  Reject before any
        # state, filter, or CSV update so one bad packet cannot poison Top-k
        # residual/vibration features.
        if previous_sample_us is not None and sample_us <= previous_sample_us:
            self._record_timestamp_rejection(
                "sensor",
                "sample_non_increasing",
                f"previous={previous_sample_us} current={sample_us} "
                f"delta_us={sample_us - previous_sample_us}",
            )
            return

        gyro = list(message.gyro_rad)
        accel = list(message.accelerometer_m_s2)
        if len(gyro) < 3 or len(accel) < 3:
            return

        yaw_rate_flu = -float(gyro[2])
        if previous_sample_us is None:
            # Initialize filters from the first accepted sample instead of
            # treating the signal level as high-frequency vibration.
            self._imu_accel_lowpass = [float(value) for value in accel[:3]]
            self._imu_gyro_lowpass = [float(value) for value in gyro[:3]]
            self._imu_accel_baseline = [float(value) for value in accel[:3]]
            self._imu_accel_low_band_lp = [float(value) for value in accel[:3]]
            self._imu_accel_control_band_lp = [float(value) for value in accel[:3]]
            self._imu_low_band_energy = 0.0
            self._imu_control_band_energy = 0.0
            self._imu_high_band_energy = 0.0
            self._imu_low_band_rms = 0.0
            self._imu_control_band_rms = 0.0
            self._imu_high_band_rms = 0.0
            self._imu_accel_hp_energy = 0.0
            self._imu_gyro_hp_energy = 0.0
            self._vibration_accel_rms = 0.0
            self._vibration_gyro_rms = 0.0
            self._latest_yaw_rate_flu = yaw_rate_flu
            self._latest_yaw_accel_flu = 0.0
            self._last_yaw_rate_sample = yaw_rate_flu
            self._topk_feature_valid = False
        else:
            delta_us = sample_us - previous_sample_us
            if delta_us > self._sensor_gap_reset_us:
                # A long positive gap is not a time-base error.  Accept the
                # sample, reset derivative/high-pass state, and wait for the
                # next normal sample before declaring Top-k features valid.
                self._sensor_timestamp_stats["large_gap_resets"] += 1
                self._imu_accel_lowpass = [float(value) for value in accel[:3]]
                self._imu_gyro_lowpass = [float(value) for value in gyro[:3]]
                self._imu_accel_baseline = [float(value) for value in accel[:3]]
                self._imu_accel_low_band_lp = [float(value) for value in accel[:3]]
                self._imu_accel_control_band_lp = [float(value) for value in accel[:3]]
                self._imu_low_band_energy = 0.0
                self._imu_control_band_energy = 0.0
                self._imu_high_band_energy = 0.0
                self._imu_low_band_rms = 0.0
                self._imu_control_band_rms = 0.0
                self._imu_high_band_rms = 0.0
                self._imu_accel_hp_energy = 0.0
                self._imu_gyro_hp_energy = 0.0
                self._vibration_accel_rms = 0.0
                self._vibration_gyro_rms = 0.0
                self._latest_yaw_rate_flu = yaw_rate_flu
                self._latest_yaw_accel_flu = 0.0
                self._last_yaw_rate_sample = yaw_rate_flu
                self._topk_feature_valid = False
            else:
                dt = delta_us / 1.0e6
                dt = min(max(dt, 1.0e-4), 0.1)
                lp_alpha = math.exp(
                    -2.0
                    * math.pi
                    * self.vibration_highpass_cutoff_hz
                    * dt
                )
                rms_alpha = math.exp(
                    -dt / max(self.vibration_rms_tau_s, 1.0e-3)
                )
                baseline_alpha = math.exp(-2.0 * math.pi * 0.20 * dt)
                low_band_alpha = math.exp(
                    -2.0 * math.pi * max(self.vibration_low_band_cutoff_hz, 0.21) * dt
                )
                control_band_alpha = math.exp(
                    -2.0 * math.pi * max(
                        self.vibration_control_band_cutoff_hz,
                        self.vibration_low_band_cutoff_hz + 0.1,
                    ) * dt
                )
                accel_hp_sq = 0.0
                gyro_hp_sq = 0.0
                low_band_sq = 0.0
                control_band_sq = 0.0
                high_band_sq = 0.0
                for index in range(3):
                    self._imu_accel_lowpass[index] = (
                        lp_alpha * self._imu_accel_lowpass[index]
                        + (1.0 - lp_alpha) * float(accel[index])
                    )
                    self._imu_gyro_lowpass[index] = (
                        lp_alpha * self._imu_gyro_lowpass[index]
                        + (1.0 - lp_alpha) * float(gyro[index])
                    )
                    self._imu_accel_baseline[index] = (
                        baseline_alpha * self._imu_accel_baseline[index]
                        + (1.0 - baseline_alpha) * float(accel[index])
                    )
                    self._imu_accel_low_band_lp[index] = (
                        low_band_alpha * self._imu_accel_low_band_lp[index]
                        + (1.0 - low_band_alpha) * float(accel[index])
                    )
                    self._imu_accel_control_band_lp[index] = (
                        control_band_alpha * self._imu_accel_control_band_lp[index]
                        + (1.0 - control_band_alpha) * float(accel[index])
                    )
                    low_component = self._imu_accel_low_band_lp[index] - self._imu_accel_baseline[index]
                    control_component = self._imu_accel_control_band_lp[index] - self._imu_accel_low_band_lp[index]
                    high_component = float(accel[index]) - self._imu_accel_control_band_lp[index]
                    low_band_sq += low_component * low_component
                    control_band_sq += control_component * control_component
                    high_band_sq += high_component * high_component
                    accel_hp_sq += (
                        float(accel[index])
                        - self._imu_accel_lowpass[index]
                    ) ** 2
                    gyro_hp_sq += (
                        float(gyro[index])
                        - self._imu_gyro_lowpass[index]
                    ) ** 2
                self._imu_accel_hp_energy = (
                    rms_alpha * self._imu_accel_hp_energy
                    + (1.0 - rms_alpha) * accel_hp_sq
                )
                self._imu_gyro_hp_energy = (
                    rms_alpha * self._imu_gyro_hp_energy
                    + (1.0 - rms_alpha) * gyro_hp_sq
                )
                self._imu_low_band_energy = rms_alpha * self._imu_low_band_energy + (1.0 - rms_alpha) * low_band_sq
                self._imu_control_band_energy = rms_alpha * self._imu_control_band_energy + (1.0 - rms_alpha) * control_band_sq
                self._imu_high_band_energy = rms_alpha * self._imu_high_band_energy + (1.0 - rms_alpha) * high_band_sq
                self._imu_low_band_rms = math.sqrt(max(self._imu_low_band_energy, 0.0))
                self._imu_control_band_rms = math.sqrt(max(self._imu_control_band_energy, 0.0))
                self._imu_high_band_rms = math.sqrt(max(self._imu_high_band_energy, 0.0))
                self._vibration_accel_rms = math.sqrt(
                    max(self._imu_accel_hp_energy, 0.0)
                )
                self._vibration_gyro_rms = math.sqrt(
                    max(self._imu_gyro_hp_energy, 0.0)
                )

                raw_yaw_accel = (
                    yaw_rate_flu - self._last_yaw_rate_sample
                ) / dt
                derivative_alpha = math.exp(
                    -dt / max(self.derivative_filter_tau_s, 1.0e-3)
                )
                self._latest_yaw_accel_flu = (
                    derivative_alpha * self._latest_yaw_accel_flu
                    + (1.0 - derivative_alpha) * raw_yaw_accel
                )
                self._latest_yaw_rate_flu = yaw_rate_flu
                self._last_yaw_rate_sample = yaw_rate_flu
                self._topk_feature_valid = True

        # Only validated samples update the latest message, timestamp baseline,
        # filters, and raw IMU CSV.
        self.latest_sensor.set(message)
        self._last_sensor_timestamp_us = timestamp_us
        self._last_sensor_sample_us = sample_us
        self._sensor_timestamp_stats["accepted"] += 1

        if (
            self.recording_started is None
            or self.current_scenario is None
            or self.phase not in (
                self.PHASE_SETTLE,
                self.PHASE_EVALUATE,
                self.PHASE_RECOVERY,
            )
        ):
            return

        if self.spectral_mode:
            accel_relative_us = int(
                getattr(message, "accelerometer_timestamp_relative", 0)
            )
            accel_clipping_mask = int(
                getattr(message, "accelerometer_clipping", 0)
            )
            gyro_clipping_mask = int(getattr(message, "gyro_clipping", 0))
            values_finite = finite((*accel[:3], *gyro[:3]))
            self.imu_csv.append(
                {
                    "dataset_schema_version": self.run_identity.dataset_schema_version,
                    "imu_schema_version": "SPARROW_NATIVE_IMU_SCHEMA_V1",
                    "split": self.split,
                    "flight_id": self.run_identity.flight_id,
                    "session_id": self.run_identity.session_id,
                    "boot_id": self.run_identity.boot_id,
                    "source_vehicle": self.run_identity.source_vehicle,
                    "scenario_id": str(self.current_scenario.get("id", "")),
                    "pair_id": str(self.current_scenario.get("pair_id", "")),
                    "scenario_role": str(self.current_scenario.get("scenario_role", "")),
                    "sample_index": self._native_imu_sample_index,
                    "phase": self.phase,
                    "record_time_s": self._record_time(),
                    "px4_sensor_timestamp_us": timestamp_us,
                    "px4_sample_timestamp_us": sample_us,
                    "px4_accelerometer_sample_timestamp_us": timestamp_us + accel_relative_us,
                    "host_monotonic_time_ns": host_monotonic_time_ns,
                    "host_receipt_time_ns": host_receipt_time_ns,
                    "accelerometer_x_m_s2": accel[0],
                    "accelerometer_y_m_s2": accel[1],
                    "accelerometer_z_m_s2": accel[2],
                    "gyro_x_rad_s": gyro[0],
                    "gyro_y_rad_s": gyro[1],
                    "gyro_z_rad_s": gyro[2],
                    "accelerometer_integral_dt_us": int(getattr(message, "accelerometer_integral_dt", 0)),
                    "gyro_integral_dt_us": int(getattr(message, "gyro_integral_dt", 0)),
                    "accelerometer_timestamp_relative_us": accel_relative_us,
                    "accelerometer_clipping_count": accel_clipping_mask.bit_count(),
                    "gyro_clipping_count": gyro_clipping_mask.bit_count(),
                    "accelerometer_clipping_mask": accel_clipping_mask,
                    "gyro_clipping_mask": gyro_clipping_mask,
                    # Empty means unavailable, as required by the frozen
                    # contract.  Never forge a valid-looking zero.
                    "sensor_error_count": "",
                    "device_id": "",
                    "finite_flag": int(values_finite),
                }
            )
            self._native_imu_sample_index += 1
        else:
            self.imu_csv.append(
                {
                "wall_time_s": time.time(),
                **sample_identity_fields(self.run_identity, self.current_scenario),
                **campaign_pair_fields(self.current_scenario),
                "record_time_s": self._record_time(),
                "phase": self.phase,
                "vehicle": self.vehicle,
                "namespace": self.vehicle_namespace,
                "timestamp_us": timestamp_us,
                "timestamp_sample_us": sample_us,
                "gyro_x_rad_s": gyro[0],
                "gyro_y_rad_s": gyro[1],
                "gyro_z_rad_s": gyro[2],
                "accel_x_m_s2": accel[0],
                "accel_y_m_s2": accel[1],
                "accel_z_m_s2": accel[2],
                }
            )
        self.trial_row_counts["imu"] += 1

    def _scenario_id(self) -> str:
        if self.current_scenario is None:
            return ""
        return str(self.current_scenario.get("id", ""))

    def _yaw(self) -> float:
        position = self.latest_position.message
        if position is not None:
            heading = float(getattr(position, "heading", math.nan))
            if math.isfinite(heading):
                return heading
        attitude = self.latest_attitude.message
        if attitude is None:
            return 0.0
        q = list(attitude.q)
        if len(q) != 4:
            return 0.0
        return quaternion_to_yaw(q[0], q[1], q[2], q[3])

    def _attitude_rpy(self) -> tuple[float, float, float]:
        attitude = self.latest_attitude.message
        if attitude is None:
            return math.nan, math.nan, math.nan
        q = attitude.q
        if len(q) != 4 or not finite(q):
            return math.nan, math.nan, math.nan
        return quaternion_to_rpy(float(q[0]), float(q[1]), float(q[2]), float(q[3]))

    def _altitude_agl_m(self) -> float:
        position = self.latest_position.message
        if position is None or self._takeoff_origin is None:
            return math.nan
        return float(self._takeoff_origin[2]) - float(position.z)

    def _safety_violation(self) -> tuple[str, bool] | None:
        position = self.latest_position.message
        if position is None:
            return None
        roll, pitch, _yaw = self._attitude_rpy()
        horizontal_speed = math.hypot(float(position.vx), float(position.vy))
        vertical_speed = abs(float(position.vz))
        altitude_agl = self._altitude_agl_m()
        values = (roll, pitch, horizontal_speed, vertical_speed, altitude_agl)
        if not finite(values):
            return "non-finite attitude/velocity/altitude", True

        tilt_deg = math.degrees(max(abs(roll), abs(pitch)))
        if tilt_deg > self.hard_max_tilt_deg:
            return f"hard tilt limit exceeded: {tilt_deg:.1f} deg", True
        if horizontal_speed > self.hard_max_horizontal_speed_m_s:
            return f"hard horizontal speed limit exceeded: {horizontal_speed:.2f} m/s", True
        if vertical_speed > self.hard_max_vertical_speed_m_s:
            return f"hard vertical speed limit exceeded: {vertical_speed:.2f} m/s", True
        if altitude_agl < self.minimum_altitude_agl_m:
            return f"minimum altitude violated: {altitude_agl:.2f} m AGL", True
        if altitude_agl > self.maximum_altitude_agl_m:
            return f"maximum altitude violated: {altitude_agl:.2f} m AGL", True

        scenario_safety = (
            self.current_scenario.get("safety", {})
            if self.current_scenario is not None
            else {}
        )
        soft_tilt = float(scenario_safety.get("max_tilt_deg", self.soft_max_tilt_deg))
        soft_horizontal = float(
            scenario_safety.get(
                "soft_abort_horizontal_speed_m_s",
                0.85 * self.hard_max_horizontal_speed_m_s,
            )
        )
        soft_vertical = float(
            scenario_safety.get(
                "soft_abort_vertical_speed_m_s",
                0.80 * self.hard_max_vertical_speed_m_s,
            )
        )
        if tilt_deg > soft_tilt:
            return f"scenario tilt limit exceeded: {tilt_deg:.1f} > {soft_tilt:.1f} deg", False
        if horizontal_speed > soft_horizontal:
            return f"scenario horizontal speed limit exceeded: {horizontal_speed:.2f} > {soft_horizontal:.2f} m/s", False
        if vertical_speed > soft_vertical:
            return f"scenario vertical speed limit exceeded: {vertical_speed:.2f} > {soft_vertical:.2f} m/s", False
        return None

    def _all_inputs_ready(self) -> bool:
        required = [
            self.latest_sensor,
            self.latest_position,
            self.latest_attitude,
            self.latest_status,
        ]
        if self.require_actuator_telemetry:
            required.extend(
                [
                    self.latest_allocator,
                    self.latest_actuator_motors,
                    self.latest_thrust_setpoint,
                    self.latest_torque_setpoint,
                    self.latest_battery,
                ]
            )
        return all(latest.fresh(2.0) for latest in required)

    def _position_ready(self) -> bool:
        position = self.latest_position.message
        if position is None:
            return False
        return all(
            bool(getattr(position, field, False))
            for field in ("xy_valid", "z_valid", "v_xy_valid", "v_z_valid")
        )

    def _is_offboard(self) -> bool:
        status = self.latest_status.message
        if status is None:
            return False
        offboard_state = int(
            getattr(VehicleStatus, "NAVIGATION_STATE_OFFBOARD", 14)
        )
        return (
            int(status.nav_state) == offboard_state
            and bool(getattr(status, "accepts_offboard_setpoints", True))
        )

    def _is_armed(self) -> bool:
        status = self.latest_status.message
        if status is None:
            return False
        armed_state = int(getattr(VehicleStatus, "ARMING_STATE_ARMED", 2))
        return int(status.arming_state) == armed_state

    def _preflight_ready(self) -> bool:
        status = self.latest_status.message
        if status is None:
            return False
        return (
            int(getattr(status, "system_id", -1)) == self.target_system
            and bool(getattr(status, "pre_flight_checks_pass", False))
            and not bool(getattr(status, "failsafe", False))
            and self._position_ready()
            and self._is_offboard()
        )

    def _readiness_detail(self) -> str:
        status = self.latest_status.message
        position = self.latest_position.message
        failsafe = self.latest_failsafe.message
        if status is None:
            return "vehicle_status=missing"

        fields = [
            f"system_id={int(getattr(status, 'system_id', -1))}",
            f"arming_state={int(getattr(status, 'arming_state', -1))}",
            f"nav_state={int(getattr(status, 'nav_state', -1))}",
            "accepts_offboard_setpoints="
            f"{bool(getattr(status, 'accepts_offboard_setpoints', False))}",
            "pre_flight_checks_pass="
            f"{bool(getattr(status, 'pre_flight_checks_pass', False))}",
            f"failsafe={bool(getattr(status, 'failsafe', False))}",
        ]
        if position is not None:
            fields.extend(
                [
                    f"xy_valid={bool(getattr(position, 'xy_valid', False))}",
                    f"z_valid={bool(getattr(position, 'z_valid', False))}",
                    f"v_xy_valid={bool(getattr(position, 'v_xy_valid', False))}",
                    f"v_z_valid={bool(getattr(position, 'v_z_valid', False))}",
                    f"x={float(getattr(position, 'x', math.nan)):.3f}",
                    f"y={float(getattr(position, 'y', math.nan)):.3f}",
                    f"z={float(getattr(position, 'z', math.nan)):.3f}",
                    f"vx={float(getattr(position, 'vx', math.nan)):.3f}",
                    f"vy={float(getattr(position, 'vy', math.nan)):.3f}",
                    f"vz={float(getattr(position, 'vz', math.nan)):.3f}",
                ]
            )
        if failsafe is not None:
            fields.extend(
                [
                    "offboard_control_signal_lost="
                    f"{bool(getattr(failsafe, 'offboard_control_signal_lost', False))}",
                    "manual_control_signal_lost="
                    f"{bool(getattr(failsafe, 'manual_control_signal_lost', False))}",
                    "gcs_connection_lost="
                    f"{bool(getattr(failsafe, 'gcs_connection_lost', False))}",
                ]
            )
        return " ".join(fields)

    def _log_readiness_periodically(self, label: str) -> None:
        now = time.monotonic()
        if now - self._last_readiness_log >= 1.0:
            self.get_logger().info(f"{label}: {self._readiness_detail()}")
            self._last_readiness_log = now

    def _last_ack_result(self, command: int) -> int | None:
        record = self.last_command_ack.get(int(command))
        if record is None:
            return None
        return int(record["result"])

    def _land_detector_landed(self) -> bool:
        message = self.latest_land_detected.message
        if message is None:
            return False
        return bool(getattr(message, "landed", False))

    def _near_takeoff_ground(self) -> bool:
        position = self.latest_position.message
        if position is None or self._takeoff_origin is None:
            return False
        x0, y0, z0, _yaw0 = self._takeoff_origin
        dx = float(position.x) - x0
        dy = float(position.y) - y0
        dz = float(position.z) - z0
        horizontal_error = math.hypot(dx, dy)
        vertical_error = abs(dz)
        speed = math.sqrt(
            float(position.vx) ** 2
            + float(position.vy) ** 2
            + float(position.vz) ** 2
        )
        return (
            horizontal_error <= 1.5
            and vertical_error <= 0.30
            and speed <= 0.35
        )

    def _landing_complete(self) -> bool:
        return self._land_detector_landed() or self._near_takeoff_ground()

    def _send_land_command(self) -> None:
        nan = float("nan")
        self._send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_NAV_LAND,
            param1=nan,
            param2=nan,
            param3=nan,
            param4=nan,
            param5=nan,
            param6=nan,
            param7=nan,
        )
        self._last_vehicle_command = time.monotonic()
        self._landing_command_sent = True

    def _set_phase(self, phase: str, detail: str = "") -> None:
        self.phase = phase
        self.phase_started = time.monotonic()
        if phase != self.PHASE_EVALUATE:
            self._last_wrench = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            self._last_wrench_body = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            self._last_disturbance_gain = 0.0
        if self.recording_started is not None:
            self.event_csv.append(
                {
                    "wall_time_s": time.time(),
                    "record_time_s": self._record_time(),
                    "scenario_id": self._scenario_id(),
                    "event": "phase_change",
                    "phase": phase,
                    "detail": detail,
                }
            )
        self.get_logger().info(
            f"vehicle={self.vehicle} scenario={self._scenario_id()} "
            f"phase={phase} {detail}"
        )

    def _send_vehicle_command(
        self,
        command: int,
        *,
        param1: float = 0.0,
        param2: float = 0.0,
        param3: float = 0.0,
        param4: float = 0.0,
        param5: float = 0.0,
        param6: float = 0.0,
        param7: float = 0.0,
    ) -> None:
        message = VehicleCommand()
        message.timestamp = self._timestamp_us()
        message.param1 = float(param1)
        message.param2 = float(param2)
        message.param3 = float(param3)
        message.param4 = float(param4)
        message.param5 = float(param5)
        message.param6 = float(param6)
        message.param7 = float(param7)
        message.command = int(command)
        message.target_system = self.target_system
        message.target_component = 1
        message.source_system = 1
        message.source_component = 1
        message.confirmation = 0
        message.from_external = True
        self.command_publisher.publish(message)

    def _capture_takeoff_origin(self) -> None:
        position = self.latest_position.message
        if position is None:
            return
        x = float(position.x)
        y = float(position.y)
        z = float(position.z)
        yaw = self._yaw()
        if all(math.isfinite(value) for value in (x, y, z, yaw)):
            self._takeoff_origin = (x, y, z, yaw)

    def _publish_takeoff_setpoint(self) -> None:
        if self._takeoff_origin is None:
            self._capture_takeoff_origin()
        if self._takeoff_origin is None:
            return

        x0, y0, z0, yaw0 = self._takeoff_origin

        mode = OffboardControlMode()
        mode.timestamp = self._timestamp_us()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        if hasattr(mode, "thrust_and_torque"):
            mode.thrust_and_torque = False
        if hasattr(mode, "direct_actuator"):
            mode.direct_actuator = False
        self.offboard_publisher.publish(mode)

        setpoint = TrajectorySetpoint()
        setpoint.timestamp = self._timestamp_us()
        nan = float("nan")
        setpoint.position = [
            x0,
            y0,
            z0 - abs(self.takeoff_altitude_m),
        ]
        setpoint.velocity = [nan, nan, nan]
        setpoint.acceleration = list(validated_aegis_acceleration(
            self.latest_aegis_compensation.message,
            time.monotonic()
            - self.latest_aegis_compensation.received_monotonic,
            self.aegis_compensation_enabled,
            self.aegis_max_compensation_m_s2,
        ))
        setpoint.jerk = [nan, nan, nan]
        setpoint.yaw = yaw0
        setpoint.yawspeed = nan
        self.trajectory_publisher.publish(setpoint)
        self._prestream_publish_count += 1

    def _publish_recenter_setpoint(self) -> None:
        if self._takeoff_origin is None:
            return
        x0, y0, z0, yaw0 = self._takeoff_origin
        mode = OffboardControlMode()
        mode.timestamp = self._timestamp_us()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        if hasattr(mode, "thrust_and_torque"):
            mode.thrust_and_torque = False
        if hasattr(mode, "direct_actuator"):
            mode.direct_actuator = False
        self.offboard_publisher.publish(mode)
        setpoint = TrajectorySetpoint()
        setpoint.timestamp = self._timestamp_us()
        nan = float("nan")
        setpoint.position = [x0, y0, z0 - abs(self.takeoff_altitude_m)]
        setpoint.velocity = [nan, nan, nan]
        setpoint.acceleration = [nan, nan, nan]
        setpoint.jerk = [nan, nan, nan]
        setpoint.yaw = yaw0
        setpoint.yawspeed = nan
        self.trajectory_publisher.publish(setpoint)

    def _recenter_complete(self) -> bool:
        position = self.latest_position.message
        if position is None or self._takeoff_origin is None:
            return False
        x0, y0, z0, _ = self._takeoff_origin
        target_z = z0 - abs(self.takeoff_altitude_m)
        horizontal = math.hypot(float(position.x) - x0, float(position.y) - y0)
        vertical = abs(float(position.z) - target_z)
        speed = math.sqrt(float(position.vx) ** 2 + float(position.vy) ** 2 + float(position.vz) ** 2)
        return (
            horizontal <= self.recenter_horizontal_tolerance_m
            and vertical <= self.recenter_vertical_tolerance_m
            and speed <= self.recenter_speed_tolerance_m_s
        )

    def _inside_operating_radius(self) -> bool:
        position = self.latest_position.message
        if position is None or self._takeoff_origin is None:
            return True
        x0, y0, _z0, _yaw0 = self._takeoff_origin
        return math.hypot(float(position.x) - x0, float(position.y) - y0) <= self.operating_radius_m

    def _control_mode(self) -> str:
        if self.current_scenario is None:
            return "velocity"
        mode = str(self.current_scenario.get("control_mode", "velocity")).strip().lower()
        if mode not in {"velocity", "position_hold"}:
            raise ValueError(f"Unsupported scenario control_mode: {mode}")
        return mode

    def _position_hold_errors(self) -> tuple[float, float, float, float]:
        position = self.latest_position.message
        origin = self._scenario_hold_origin
        if position is None or origin is None:
            return 0.0, 0.0, 0.0, 0.0
        north = float(position.x) - origin[0]
        east = float(position.y) - origin[1]
        down = float(position.z) - origin[2]
        body_x, body_y, _body_z = ned_velocity_to_body_flu(
            north, east, down, origin[3]
        )
        return body_x, body_y, math.hypot(north, east), abs(down)

    def _update_velocity_error_rate(self, error_xy: tuple[float, float]) -> None:
        now = time.monotonic()
        if self._last_error_update_monotonic is None:
            self._last_error_update_monotonic = now
            self._last_velocity_error = error_xy
            self._velocity_error_rate = (0.0, 0.0)
            return
        dt = now - self._last_error_update_monotonic
        if dt < 0.5 / max(self.control_hz, 1.0):
            return
        dt = min(max(dt, 1.0e-4), 0.2)
        raw = tuple(
            (error_xy[index] - self._last_velocity_error[index]) / dt
            for index in range(2)
        )
        alpha = math.exp(-dt / max(self.derivative_filter_tau_s, 1.0e-3))
        self._velocity_error_rate = tuple(
            alpha * self._velocity_error_rate[index] + (1.0 - alpha) * raw[index]
            for index in range(2)
        )
        self._last_velocity_error = error_xy
        self._last_error_update_monotonic = now

    def _update_residual_rate(
        self,
        residual_xy: tuple[float, float],
    ) -> None:
        now = time.monotonic()
        if self._last_residual_update_monotonic is not None:
            dt = min(
                max(now - self._last_residual_update_monotonic, 1.0e-4),
                0.2,
            )
            raw = tuple(
                (residual_xy[i] - self._last_residual_xy[i]) / dt
                for i in range(2)
            )
            alpha = math.exp(-dt / max(self.derivative_filter_tau_s, 1.0e-3))
            self._residual_rate_xy = tuple(
                alpha * self._residual_rate_xy[i] + (1.0 - alpha) * raw[i]
                for i in range(2)
            )
        self._last_residual_xy = residual_xy
        self._last_residual_update_monotonic = now

    @staticmethod
    def _finite_scalar(message: Any | None, field: str, default: float = 0.0) -> float:
        if message is None:
            return float(default)
        try:
            value = float(getattr(message, field, default))
        except (TypeError, ValueError):
            return float(default)
        return value if math.isfinite(value) else float(default)

    @staticmethod
    def _vector3(message: Any | None, field: str) -> tuple[float, float, float]:
        if message is None:
            return 0.0, 0.0, 0.0
        values = list(getattr(message, field, [0.0, 0.0, 0.0]))
        values = (values + [0.0, 0.0, 0.0])[:3]
        result = tuple(float(value) if math.isfinite(float(value)) else 0.0 for value in values)
        return result[0], result[1], result[2]

    def _actuator_metrics(self) -> dict[str, float | int]:
        allocator = self.latest_allocator.message
        motors = self.latest_actuator_motors.message
        thrust_sp = self.latest_thrust_setpoint.message
        torque_sp = self.latest_torque_setpoint.message
        battery = self.latest_battery.message
        attitude_sp = self.latest_attitude_setpoint.message
        local_position_sp = self.latest_local_position_setpoint.message

        controls_raw = (
            list(getattr(motors, "control", [])) if motors is not None else []
        )
        motor_commands = [
            float(value) if math.isfinite(float(value)) else 0.0
            for value in (controls_raw + [0.0] * 12)[:12]
        ]
        saturation_raw = (
            list(getattr(allocator, "actuator_saturation", []))
            if allocator is not None
            else []
        )
        actuator_summary = summarize_actuators(
            controls_raw,
            saturation_raw,
            near_upper_threshold=self.motor_near_upper_threshold,
        )

        unallocated_thrust = self._vector3(allocator, "unallocated_thrust")
        unallocated_torque = self._vector3(allocator, "unallocated_torque")
        thrust_xyz = self._vector3(thrust_sp, "xyz")
        torque_xyz = self._vector3(torque_sp, "xyz")
        attitude_thrust_body = self._vector3(attitude_sp, "thrust_body")
        local_accel_body = ned_velocity_to_body_flu(
            *self._vector3(local_position_sp, "acceleration"),
            self._yaw(),
        )
        local_thrust_body = ned_velocity_to_body_flu(
            *self._vector3(local_position_sp, "thrust"),
            self._yaw(),
        )
        roll, pitch, _yaw = self._attitude_rpy()
        attitude_roll_sp = self._finite_scalar(attitude_sp, "roll_body")
        attitude_pitch_sp = self._finite_scalar(attitude_sp, "pitch_body")

        telemetry_fresh = all(
            latest.fresh(2.0)
            for latest in (
                self.latest_allocator,
                self.latest_actuator_motors,
                self.latest_thrust_setpoint,
                self.latest_torque_setpoint,
                self.latest_battery,
                self.latest_attitude_setpoint,
                self.latest_local_position_setpoint,
            )
        )
        return {
            "actuator_telemetry_fresh": int(telemetry_fresh),
            "thrust_setpoint_achieved": int(
                bool(getattr(allocator, "thrust_setpoint_achieved", False))
            ),
            "torque_setpoint_achieved": int(
                bool(getattr(allocator, "torque_setpoint_achieved", False))
            ),
            "unallocated_thrust_x": unallocated_thrust[0],
            "unallocated_thrust_y": unallocated_thrust[1],
            "unallocated_thrust_z": unallocated_thrust[2],
            "unallocated_thrust_norm": vector_norm(unallocated_thrust),
            "unallocated_torque_x": unallocated_torque[0],
            "unallocated_torque_y": unallocated_torque[1],
            "unallocated_torque_z": unallocated_torque[2],
            "unallocated_torque_norm": vector_norm(unallocated_torque),
            **actuator_summary,
            "actuator_motors_timestamp_sample_us": int(
                getattr(motors, "timestamp_sample", 0)
            ),
            **{
                f"motor_command_{index}": value
                for index, value in enumerate(motor_commands)
            },
            "vehicle_attitude_setpoint_timestamp_us": int(
                getattr(attitude_sp, "timestamp", 0)
            ),
            "vehicle_attitude_setpoint_roll_rad": attitude_roll_sp,
            "vehicle_attitude_setpoint_pitch_rad": attitude_pitch_sp,
            "vehicle_attitude_setpoint_yaw_rad": self._finite_scalar(
                attitude_sp, "yaw_body"
            ),
            "vehicle_attitude_error_roll_rad": attitude_roll_sp - roll,
            "vehicle_attitude_error_pitch_rad": attitude_pitch_sp - pitch,
            "vehicle_attitude_setpoint_thrust_body_x": attitude_thrust_body[0],
            "vehicle_attitude_setpoint_thrust_body_y": attitude_thrust_body[1],
            "vehicle_attitude_setpoint_thrust_body_z": attitude_thrust_body[2],
            "vehicle_local_position_setpoint_timestamp_us": int(
                getattr(local_position_sp, "timestamp", 0)
            ),
            "vehicle_local_position_setpoint_accel_body_x_m_s2": local_accel_body[0],
            "vehicle_local_position_setpoint_accel_body_y_m_s2": local_accel_body[1],
            "vehicle_local_position_setpoint_accel_body_z_m_s2": local_accel_body[2],
            "vehicle_local_position_setpoint_thrust_body_x": local_thrust_body[0],
            "vehicle_local_position_setpoint_thrust_body_y": local_thrust_body[1],
            "vehicle_local_position_setpoint_thrust_body_z": local_thrust_body[2],
            "vehicle_thrust_setpoint_timestamp_sample_us": int(
                getattr(thrust_sp, "timestamp_sample", 0)
            ),
            "vehicle_thrust_setpoint_x": thrust_xyz[0],
            "vehicle_thrust_setpoint_y": thrust_xyz[1],
            "vehicle_thrust_setpoint_z": thrust_xyz[2],
            "vehicle_thrust_setpoint_norm": vector_norm(thrust_xyz),
            "vehicle_torque_setpoint_x": torque_xyz[0],
            "vehicle_torque_setpoint_y": torque_xyz[1],
            "vehicle_torque_setpoint_z": torque_xyz[2],
            "vehicle_torque_setpoint_norm": vector_norm(torque_xyz),
            "battery_connected": int(bool(getattr(battery, "connected", False))),
            "battery_voltage_v": self._finite_scalar(battery, "voltage_v", 0.0),
            "battery_current_a": self._finite_scalar(battery, "current_a", -1.0),
            "battery_remaining": self._finite_scalar(battery, "remaining", -1.0),
        }

    def _publish_position_hold_setpoint(
        self,
        horizontal_target: tuple[float, float] | None = None,
    ) -> tuple[float, float, float, float]:
        if self._scenario_hold_origin is None:
            position = self.latest_position.message
            if position is None:
                return 0.0, 0.0, 0.0, 0.0
            self._scenario_hold_origin = (
                float(position.x), float(position.y), float(position.z), self._yaw()
            )
        origin = self._scenario_hold_origin
        target_x, target_y = (
            horizontal_target
            if horizontal_target is not None
            else (origin[0], origin[1])
        )
        mode = OffboardControlMode()
        mode.timestamp = self._timestamp_us()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        if hasattr(mode, "thrust_and_torque"):
            mode.thrust_and_torque = False
        if hasattr(mode, "direct_actuator"):
            mode.direct_actuator = False
        self.offboard_publisher.publish(mode)

        setpoint = TrajectorySetpoint()
        setpoint.timestamp = self._timestamp_us()
        nan = float("nan")
        setpoint.position = [target_x, target_y, origin[2]]
        setpoint.velocity = [nan, nan, nan]
        setpoint.acceleration = list(validated_aegis_acceleration(
            self.latest_aegis_compensation.message,
            time.monotonic()
            - self.latest_aegis_compensation.received_monotonic,
            self.aegis_compensation_enabled,
            self.aegis_max_compensation_m_s2,
        ))
        setpoint.jerk = [nan, nan, nan]
        setpoint.yaw = origin[3]
        setpoint.yawspeed = nan
        self.trajectory_publisher.publish(setpoint)
        self._update_command_derivative((0.0, 0.0, 0.0, 0.0))
        return 0.0, 0.0, 0.0, 0.0

    def _publish_scenario_setpoint(self) -> tuple[float, float, float, float]:
        settle_target = (
            self.current_scenario.get("settle_position_ned_m")
            if self.current_scenario is not None
            and self.phase == self.PHASE_SETTLE
            else None
        )
        if (
            isinstance(settle_target, (list, tuple))
            and len(settle_target) == 2
        ):
            return self._publish_position_hold_setpoint(
                (float(settle_target[0]), float(settle_target[1]))
            )
        if self._control_mode() == "position_hold":
            return self._publish_position_hold_setpoint()
        return self._publish_velocity_setpoint()

    def _capability_condition_reached(
        self,
        name: str,
        active: bool,
        hold_seconds: float,
        now: float,
    ) -> bool:
        if not active:
            self._capability_condition_started[name] = None
            return False
        started = self._capability_condition_started.get(name)
        if started is None:
            self._capability_condition_started[name] = now
            return False
        return now - started >= max(0.0, hold_seconds)

    def _update_capability_probe(
        self,
        error_xy: tuple[float, float],
        actuator: dict[str, float | int],
    ) -> None:
        if self.current_scenario is None or self.phase != self.PHASE_EVALUATE:
            return
        probe = self.current_scenario.get("capability_probe", {})
        if not bool(probe.get("enabled", False)) or self._capability_limit_reached:
            return
        force_n = vector_norm(self._last_wrench[:3])
        if force_n < float(probe.get("minimum_force_n", 0.25)):
            return
        now = time.monotonic()
        position_error = self._position_hold_errors()[2]
        velocity_error = math.hypot(error_xy[0], error_xy[1])
        allocator_active = (
            int(actuator["allocator_hard_saturation"]) != 0
            or int(actuator["thrust_setpoint_achieved"]) == 0
            or int(actuator["torque_setpoint_achieved"]) == 0
            or float(actuator["unallocated_thrust_norm"]) > 1.0e-3
            or float(actuator["unallocated_torque_norm"]) > 1.0e-3
        )
        headroom_active = (
            int(actuator["motor_valid_count"]) > 0
            and float(actuator["motor_headroom_min"])
            <= float(probe.get("motor_headroom_threshold", 0.035))
        )
        position_active = (
            self._control_mode() == "position_hold"
            and position_error >= float(probe.get("position_error_threshold_m", 0.75))
        )
        velocity_active = (
            self._control_mode() == "velocity"
            and velocity_error >= float(probe.get("velocity_error_threshold_m_s", 1.0))
        )

        checks = [
            (
                1,
                "allocator_unachievable_or_hard_saturation",
                self._capability_condition_reached(
                    "allocator", allocator_active, float(probe.get("allocator_hold_seconds", 0.20)), now
                ),
                max(position_error, velocity_error),
            ),
            (
                2,
                "motor_headroom_exhausted",
                self._capability_condition_reached(
                    "headroom", headroom_active, float(probe.get("motor_headroom_hold_seconds", 0.30)), now
                ),
                max(position_error, velocity_error),
            ),
            (
                3,
                "position_hold_deviation",
                self._capability_condition_reached(
                    "position", position_active, float(probe.get("position_error_hold_seconds", 0.50)), now
                ),
                position_error,
            ),
            (
                4,
                "velocity_tracking_loss",
                self._capability_condition_reached(
                    "velocity", velocity_active, float(probe.get("velocity_error_hold_seconds", 0.50)), now
                ),
                velocity_error,
            ),
        ]
        for code, reason, reached, tracking_error in checks:
            if not reached:
                continue
            self._capability_limit_reached = True
            self._capability_limit_code = code
            self._capability_limit_reason = reason
            self._capability_limit_force_n = force_n
            self._capability_limit_motor_headroom = float(actuator["motor_headroom_min"])
            self._capability_limit_tracking_error = tracking_error
            detail = (
                f"reason={reason} force_n={force_n:.3f} "
                f"headroom={self._capability_limit_motor_headroom:.3f} "
                f"tracking_error={tracking_error:.3f}"
            )
            self.event_csv.append(
                {
                    "wall_time_s": time.time(),
                    "record_time_s": self._record_time(),
                    "scenario_id": self._scenario_id(),
                    "event": "capability_limit_reached",
                    "phase": self.phase,
                    "detail": detail,
                }
            )
            self.get_logger().warning(f"Capability limit reached: {detail}")
            self._set_phase(self.PHASE_RECOVERY, detail)
            return

    def _update_command_derivative(
        self,
        command: tuple[float, float, float, float],
    ) -> None:
        """Update causal reference acceleration/jerk and command age.

        The derivative filters are identical during collection and feature
        export so the MATLAB model sees runtime-observable signals only.
        """
        now = time.monotonic()
        if (
            self._last_command_feature_time is not None
            and now - self._last_command_feature_time
            < 0.5 / max(self.control_hz, 1.0)
        ):
            return

        if self._last_command_feature_time is not None:
            dt = min(max(now - self._last_command_feature_time, 1.0e-4), 0.2)
            command_delta = tuple(
                command[i] - self._last_command_body[i] for i in range(4)
            )
            raw_accel = tuple(value / dt for value in command_delta)
            alpha = math.exp(-dt / max(self.derivative_filter_tau_s, 1.0e-3))
            previous_accel = self._command_body_accel
            filtered_accel = tuple(
                alpha * previous_accel[i] + (1.0 - alpha) * raw_accel[i]
                for i in range(4)
            )
            raw_jerk = tuple(
                (filtered_accel[i] - previous_accel[i]) / dt
                for i in range(4)
            )
            self._command_body_jerk = tuple(
                alpha * self._command_body_jerk[i]
                + (1.0 - alpha) * raw_jerk[i]
                for i in range(4)
            )
            self._last_command_accel = previous_accel
            self._command_body_accel = filtered_accel

            if math.hypot(command_delta[0], command_delta[1]) >= 0.02:
                self._last_significant_command_change_monotonic = now

        self._last_command_feature_time = now
        self._last_command_body = command


    def _current_command_body(self) -> tuple[float, float, float, float]:
        if self.current_scenario is None or self.phase != self.PHASE_EVALUATE:
            self._last_command_gain = 0.0
            self._last_command_gains = (0.0, 0.0, 0.0, 0.0)
            result = (0.0, 0.0, 0.0, 0.0)
            self._update_command_derivative(result)
            return result

        command = self.current_scenario.get("command_body_flu", {})
        profiles = self.current_scenario.get("command_profiles", {})
        legacy_profile = self.current_scenario.get("command_profile")
        axis_names = ("vx", "vy", "vz", "yaw")
        keys = ("vx_m_s", "vy_m_s", "vz_m_s", "yaw_rate_rad_s")
        gains: list[float] = []
        values: list[float] = []
        elapsed = self._phase_time()
        for axis, key in zip(axis_names, keys, strict=True):
            profile = profiles.get(axis, legacy_profile)
            gain = command_profile_gain(profile, elapsed) if profile else 1.0
            gains.append(float(gain))
            values.append(float(command.get(key, 0.0)) * float(gain))

        horizontal_limit = float(
            self.scenario_document.get("horizontal_speed_norm_limit_m_s", math.hypot(3.0, 2.5))
        )
        horizontal = math.hypot(values[0], values[1])
        if horizontal > horizontal_limit > 0.0:
            scale = horizontal_limit / horizontal
            values[0] *= scale
            values[1] *= scale

        result = (values[0], values[1], values[2], values[3])
        command_frame = str(
            self.current_scenario.get("command_frame", "body_flu")
        ).lower()
        if command_frame == "sparrow_visual_flu":
            result = sparrow_visual_velocity_to_body_flu(*result)
        hold = self.current_scenario.get("cross_track_hold", {})
        position = self.latest_position.message
        if (
            bool(hold.get("enabled", False))
            and position is not None
            and self._takeoff_origin is not None
        ):
            origin = hold.get("origin_ned_m", self._takeoff_origin[:2])
            if not isinstance(origin, (list, tuple)) or len(origin) != 2:
                origin = self._takeoff_origin[:2]
            yaw = self._yaw()
            north, east, _ = body_flu_velocity_to_ned(*result[:3], yaw)
            north, east = cross_track_corrected_ned_velocity(
                north,
                east,
                float(position.x),
                float(position.y),
                float(origin[0]),
                float(origin[1]),
                float(hold.get("gain_s_inv", 0.25)),
                float(hold.get("maximum_correction_m_s", 0.12)),
            )
            body = ned_velocity_to_body_flu(north, east, 0.0, yaw)
            result = body[0], body[1], result[2], result[3]
        self._last_command_gains = (gains[0], gains[1], gains[2], gains[3])
        self._last_command_gain = max(abs(value) for value in gains)
        self._update_command_derivative(result)
        return result

    def _publish_velocity_setpoint(self) -> tuple[float, float, float, float]:
        vx, vy, vz, yaw_rate_flu = self._current_command_body()
        yaw = self._yaw()
        vn, ve, _requested_vd = body_flu_velocity_to_ned(vx, vy, vz, yaw)
        if self._takeoff_origin is None:
            return vn, ve, 0.0, -yaw_rate_flu
        target_z = self._takeoff_origin[2] - abs(self.takeoff_altitude_m)
        position_target, velocity_target = mixed_xy_velocity_z_position_targets(
            vn, ve, target_z
        )

        mode = OffboardControlMode()
        mode.timestamp = self._timestamp_us()
        # PX4 supports per-axis mixed TrajectorySetpoint control. NaN x/y
        # position selects horizontal velocity control, while finite z selects
        # vertical position hold. This prevents the multi-metre z drift seen
        # when all three axes were sent as velocity with vz=0.
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        if hasattr(mode, "thrust_and_torque"):
            mode.thrust_and_torque = False
        if hasattr(mode, "direct_actuator"):
            mode.direct_actuator = False
        self.offboard_publisher.publish(mode)

        setpoint = TrajectorySetpoint()
        setpoint.timestamp = self._timestamp_us()
        nan = float("nan")
        setpoint.position = position_target
        setpoint.velocity = velocity_target
        setpoint.acceleration = list(validated_aegis_acceleration(
            self.latest_aegis_compensation.message,
            time.monotonic()
            - self.latest_aegis_compensation.received_monotonic,
            self.aegis_compensation_enabled,
            self.aegis_max_compensation_m_s2,
        ))
        setpoint.jerk = [nan, nan, nan]
        setpoint.yaw, setpoint.yawspeed = moving_yaw_targets(
            self.current_scenario, yaw_rate_flu,
        )
        self.trajectory_publisher.publish(setpoint)
        return vn, ve, 0.0, -yaw_rate_flu

    def _disturbance(self) -> tuple[float, ...]:
        if self.current_scenario is None or self.phase != self.PHASE_EVALUATE:
            return (0.0,) * 13

        disturbance = self.current_scenario.get("disturbance", {})
        events = disturbance.get("events", [])
        if not isinstance(events, list):
            events = [disturbance]
        default_frame = str(disturbance.get("frame", "body_flu")).lower()
        phase_time = self._phase_time()
        world_force = [0.0, 0.0, 0.0]
        world_torque = [0.0, 0.0, 0.0]
        body_force = [0.0, 0.0, 0.0]
        body_torque = [0.0, 0.0, 0.0]
        maximum_gain = 0.0
        yaw = self._yaw()

        for item in events:
            start = float(item.get("event_start_seconds", 0.0))
            duration = float(item.get("event_duration_seconds", 0.0))
            envelope = smooth_step_gain(
                phase_time,
                start,
                duration,
                float(item.get("rise_seconds", 0.15)),
                float(item.get("fall_seconds", 0.20)),
            )
            local = max(0.0, phase_time - start)
            waveform = command_profile_gain(item.get("profile"), local) if item.get("profile") else 1.0
            gain = envelope * waveform
            maximum_gain = max(maximum_gain, abs(gain))
            force = [gain * float(value) for value in item.get("force_n", [0.0, 0.0, 0.0])]
            torque = [gain * float(value) for value in item.get("torque_nm", [0.0, 0.0, 0.0])]
            frame = str(item.get("frame", default_frame)).lower()

            if frame == "body_flu":
                force_world = body_flu_vector_to_enu(force[0], force[1], force[2], yaw)
                torque_world = body_flu_vector_to_enu(torque[0], torque[1], torque[2], yaw)
                for index in range(3):
                    body_force[index] += force[index]
                    body_torque[index] += torque[index]
                    world_force[index] += force_world[index]
                    world_torque[index] += torque_world[index]
            elif frame == "world_enu":
                force_body = enu_vector_to_body_flu(force[0], force[1], force[2], yaw)
                torque_body_value = enu_vector_to_body_flu(torque[0], torque[1], torque[2], yaw)
                for index in range(3):
                    world_force[index] += force[index]
                    world_torque[index] += torque[index]
                    body_force[index] += force_body[index]
                    body_torque[index] += torque_body_value[index]
            else:
                raise ValueError(f"Unsupported disturbance frame: {frame}")

        return (
            world_force[0], world_force[1], world_force[2],
            world_torque[0], world_torque[1], world_torque[2],
            body_force[0], body_force[1], body_force[2],
            body_torque[0], body_torque[1], body_torque[2],
            maximum_gain,
        )

    def _publish_wrench(self) -> tuple[float, ...]:
        values = self._disturbance()
        fx, fy, fz, tx, ty, tz = values[:6]
        body_fx, body_fy, body_fz, body_tx, body_ty, body_tz = values[6:12]
        gain = values[12]
        message = EntityWrench()
        message.entity.name = self.entity_name
        message.entity.type = getattr(Entity, "MODEL", 2)
        message.wrench.force.x = fx
        message.wrench.force.y = fy
        message.wrench.force.z = fz
        message.wrench.torque.x = tx
        message.wrench.torque.y = ty
        message.wrench.torque.z = tz
        self.wrench_publisher.publish(message)
        self._last_wrench = (fx, fy, fz, tx, ty, tz)
        self._last_wrench_body = (
            body_fx, body_fy, body_fz, body_tx, body_ty, body_tz
        )
        self._last_disturbance_gain = gain
        return self._last_wrench

    def _log_control(
        self,
        ned_reference: tuple[float, float, float, float],
    ) -> None:
        if self.recording_started is None or self.current_scenario is None:
            return
        position = self.latest_position.message
        attitude = self.latest_attitude.message
        status = self.latest_status.message
        if position is None or status is None:
            return

        body = self._current_command_body()
        fx, fy, fz, tx, ty, tz = self._last_wrench
        body_fx, body_fy, body_fz, body_tx, body_ty, body_tz = self._last_wrench_body
        roll, pitch, yaw = self._attitude_rpy()
        sensor = self.latest_sensor.message
        measured_body = ned_velocity_to_body_flu(
            float(position.vx), float(position.vy), float(position.vz), self._yaw()
        )
        error = tuple(body[i] - measured_body[i] for i in range(3))
        yaw_error = body[3] - self._latest_yaw_rate_flu
        self._update_velocity_error_rate((error[0], error[1]))
        residual = tuple(
            self._measured_body_accel[i] - self._command_body_accel[i]
            for i in range(3)
        )
        self._update_residual_rate((residual[0], residual[1]))
        yaw_residual = self._latest_yaw_accel_flu - self._command_body_accel[3]
        position_error = self._position_hold_errors()
        actuator = self._actuator_metrics()
        probe = self.current_scenario.get("capability_probe", {})

        row: dict[str, Any] = {
            "wall_time_s": time.time(),
            **sample_identity_fields(self.run_identity, self.current_scenario),
            **campaign_pair_fields(self.current_scenario),
            "record_time_s": self._record_time(),
            "group": self.current_scenario.get("group", ""),
            "scenario_seed": int(self.current_scenario.get("seed", 0)),
            "severity": self.current_scenario.get("severity", ""),
            "sample_weight": float(self.current_scenario.get("sample_weight", 1.0)),
            "tracking_expectation": self.current_scenario.get("tracking_expectation", ""),
            "control_mode": self._control_mode(),
            "disturbance_class": self.current_scenario.get("disturbance_class", "calm"),
            "supervisor_expected_mode": self.current_scenario.get(
                "supervisor_expected_mode", "unknown"
            ),
            "tuning_eligible": int(bool(self.current_scenario.get("tuning_eligible", True))),
            "capability_probe_active": int(bool(probe.get("enabled", False))),
            "phase": self.phase,
            "phase_time_s": self._phase_time(),
            "vehicle": self.vehicle,
            "namespace": self.vehicle_namespace,
            "px4_timestamp_us": int(getattr(sensor, "timestamp", 0)),
            "position_timestamp_sample_us": int(
                getattr(position, "timestamp_sample", 0)
            ),
            "attitude_timestamp_sample_us": int(
                getattr(attitude, "timestamp_sample", 0)
            ),
            "position_xy_valid": int(bool(getattr(position, "xy_valid", False))),
            "position_v_xy_valid": int(
                bool(getattr(position, "v_xy_valid", False))
            ),
            "position_xy_reset_counter": int(
                getattr(position, "xy_reset_counter", 0)
            ),
            "velocity_xy_reset_counter": int(
                getattr(position, "vxy_reset_counter", 0)
            ),
            "attitude_quaternion_reset_counter": int(
                getattr(attitude, "quat_reset_counter", 0)
            ),
            "vx_ref_body_flu_m_s": body[0],
            "vy_ref_body_flu_m_s": body[1],
            "vz_ref_body_flu_m_s": body[2],
            "yaw_rate_ref_body_flu_rad_s": body[3],
            "vx_ref_ned_m_s": ned_reference[0],
            "vy_ref_ned_m_s": ned_reference[1],
            "vz_ref_ned_m_s": ned_reference[2],
            "yaw_rate_ref_ned_rad_s": ned_reference[3],
            "vx_m_s": float(position.vx),
            "vy_m_s": float(position.vy),
            "vz_m_s": float(position.vz),
            "x_m": float(position.x),
            "y_m": float(position.y),
            "z_m": float(position.z),
            "position_hold_error_body_x_m": position_error[0],
            "position_hold_error_body_y_m": position_error[1],
            "position_hold_error_horizontal_m": position_error[2],
            "position_hold_error_vertical_m": position_error[3],
            "roll_rad": roll,
            "pitch_rad": pitch,
            "yaw_rad": yaw,
            "force_enu_x_n": fx,
            "force_enu_y_n": fy,
            "force_enu_z_n": fz,
            "force_magnitude_n": vector_norm((fx, fy, fz)),
            "torque_enu_x_nm": tx,
            "torque_enu_y_nm": ty,
            "torque_enu_z_nm": tz,
            "torque_magnitude_nm": vector_norm((tx, ty, tz)),
            "injected_force_body_x_n": body_fx,
            "injected_force_body_y_n": body_fy,
            "injected_force_body_z_n": body_fz,
            "injected_torque_body_x_nm": body_tx,
            "injected_torque_body_y_nm": body_ty,
            "injected_torque_body_z_nm": body_tz,
            "command_profile_gain": self._last_command_gain,
            "command_profile_gain_vx": self._last_command_gains[0],
            "command_profile_gain_vy": self._last_command_gains[1],
            "command_profile_gain_vz": self._last_command_gains[2],
            "command_profile_gain_yaw": self._last_command_gains[3],
            "disturbance_envelope_gain": self._last_disturbance_gain,
            "vx_meas_body_flu_m_s": measured_body[0],
            "vy_meas_body_flu_m_s": measured_body[1],
            "vz_meas_body_flu_m_s": measured_body[2],
            "yaw_rate_meas_body_flu_rad_s": self._latest_yaw_rate_flu,
            "velocity_error_body_x_m_s": error[0],
            "velocity_error_body_y_m_s": error[1],
            "velocity_error_body_z_m_s": error[2],
            "yaw_rate_error_body_flu_rad_s": yaw_error,
            "velocity_error_rate_body_x_m_s2": self._velocity_error_rate[0],
            "velocity_error_rate_body_y_m_s2": self._velocity_error_rate[1],
            "horizontal_speed_ref_m_s": math.hypot(body[0], body[1]),
            "horizontal_speed_meas_m_s": math.hypot(measured_body[0], measured_body[1]),
            "command_accel_body_x_m_s2": self._command_body_accel[0],
            "command_accel_body_y_m_s2": self._command_body_accel[1],
            "command_accel_body_z_m_s2": self._command_body_accel[2],
            "command_yaw_accel_body_flu_rad_s2": self._command_body_accel[3],
            "command_jerk_body_x_m_s3": self._command_body_jerk[0],
            "command_jerk_body_y_m_s3": self._command_body_jerk[1],
            "command_age_s": max(
                0.0,
                time.monotonic()
                - self._last_significant_command_change_monotonic,
            ),
            "reference_transition_active": int(
                math.hypot(
                    self._command_body_accel[0],
                    self._command_body_accel[1],
                ) >= 0.15
                or time.monotonic()
                - self._last_significant_command_change_monotonic
                <= 0.50
            ),
            "measured_accel_body_x_m_s2": self._measured_body_accel[0],
            "measured_accel_body_y_m_s2": self._measured_body_accel[1],
            "measured_accel_body_z_m_s2": self._measured_body_accel[2],
            "measured_yaw_accel_body_flu_rad_s2": self._latest_yaw_accel_flu,
            "accel_tracking_residual_body_x_m_s2": residual[0],
            "accel_tracking_residual_body_y_m_s2": residual[1],
            "accel_tracking_residual_body_z_m_s2": residual[2],
            "yaw_accel_tracking_residual_body_flu_rad_s2": yaw_residual,
            "residual_rate_body_x_m_s3": self._residual_rate_xy[0],
            "residual_rate_body_y_m_s3": self._residual_rate_xy[1],
            "imu_vibration_accel_rms_m_s2": self._vibration_accel_rms,
            "imu_vibration_gyro_rms_rad_s": self._vibration_gyro_rms,
            "imu_low_band_accel_rms_m_s2": self._imu_low_band_rms,
            "imu_control_band_accel_rms_m_s2": self._imu_control_band_rms,
            "imu_high_band_accel_rms_m_s2": self._imu_high_band_rms,
            "capability_limit_reached": int(self._capability_limit_reached),
            "capability_limit_code": self._capability_limit_code,
            "capability_limit_force_n": self._capability_limit_force_n,
            "capability_limit_motor_headroom": self._capability_limit_motor_headroom,
            "capability_limit_tracking_error": self._capability_limit_tracking_error,
            "topk_feature_valid": int(self._topk_feature_valid),
            "arming_state": int(status.arming_state),
            "nav_state": int(status.nav_state),
        }
        row.update(actuator)
        self.control_csv.append(row)
        self.trial_row_counts["control"] += 1
        self._update_capability_probe((error[0], error[1]), actuator)

    def _log_state(self) -> None:
        if self.recording_started is None or self.current_scenario is None:
            return
        position = self.latest_position.message
        status = self.latest_status.message
        if position is None or status is None:
            return
        roll, pitch, yaw = self._attitude_rpy()
        self.state_csv.append(
            {
                "wall_time_s": time.time(),
                **sample_identity_fields(self.run_identity, self.current_scenario),
                **campaign_pair_fields(self.current_scenario),
                "record_time_s": self._record_time(),
                "phase": self.phase,
                "vehicle": self.vehicle,
                "namespace": self.vehicle_namespace,
                "timestamp_us": int(position.timestamp),
                "x_m": float(position.x),
                "y_m": float(position.y),
                "z_m": float(position.z),
                "vx_m_s": float(position.vx),
                "vy_m_s": float(position.vy),
                "vz_m_s": float(position.vz),
                "roll_rad": roll,
                "pitch_rad": pitch,
                "heading_rad": yaw,
                "arming_state": int(status.arming_state),
                "nav_state": int(status.nav_state),
            }
        )
        self.trial_row_counts["state"] += 1

    def _begin_next_scenario(self) -> None:
        if self.current_scenario is not None:
            self._finish_trial(False, "")
        self.scenario_index += 1
        if self.scenario_index >= len(self.scenarios):
            self.current_scenario = None
            self._landing_command_sent = False
            self._landing_started = time.monotonic()
            self._set_phase(
                self.PHASE_LANDING,
                "all scenarios complete; commanding controlled landing",
            )
            return
        self.current_scenario = self.scenarios[self.scenario_index]
        if self.recording_started is None:
            self.recording_started = time.monotonic()
        self.trial_started_record_time = self._record_time()
        self.trial_row_counts = {"control": 0, "imu": 0, "state": 0}
        self._trial_soft_aborted = False
        self._trial_soft_abort_reason = ""
        self._last_command_feature_time = None
        self._last_command_body = (0.0, 0.0, 0.0, 0.0)
        self._command_body_accel = (0.0, 0.0, 0.0, 0.0)
        self._last_command_accel = (0.0, 0.0, 0.0, 0.0)
        self._command_body_jerk = (0.0, 0.0, 0.0, 0.0)
        self._last_significant_command_change_monotonic = time.monotonic()
        self._last_residual_update_monotonic = None
        self._last_residual_xy = (0.0, 0.0)
        self._residual_rate_xy = (0.0, 0.0)
        self._last_error_update_monotonic = None
        self._last_velocity_error = (0.0, 0.0)
        self._velocity_error_rate = (0.0, 0.0)
        position = self.latest_position.message
        self._scenario_hold_origin = (
            (float(position.x), float(position.y), float(position.z), self._yaw())
            if position is not None
            else None
        )
        self._capability_condition_started = {
            "position": None, "velocity": None, "allocator": None, "headroom": None
        }
        self._capability_limit_reached = False
        self._capability_limit_code = 0
        self._capability_limit_reason = ""
        self._capability_limit_force_n = 0.0
        self._capability_limit_motor_headroom = 1.0
        self._capability_limit_tracking_error = 0.0
        self._last_wrench = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self._last_wrench_body = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        if self.require_wrench_bridge and self.wrench_publisher.get_subscription_count() == 0:
            self._abort(
                "No ros_gz_bridge subscriber on "
                f"/world/{self.world_name}/wrench"
            )
            return
        self._set_phase(self.PHASE_SETTLE, "scenario start")

    def _finish_trial(self, aborted: bool, reason: str) -> None:
        if self.current_scenario is None:
            return
        if self._trial_soft_aborted and not aborted:
            aborted = True
            reason = self._trial_soft_abort_reason
            self.soft_aborted_trials += 1
        end = self._record_time()
        self.trials_csv.append(
            {
                **sample_identity_fields(self.run_identity, self.current_scenario),
                **campaign_pair_fields(self.current_scenario),
                "group": self.current_scenario.get("group", ""),
                "scenario_seed": int(self.current_scenario.get("seed", 0)),
                "severity": self.current_scenario.get("severity", ""),
                "sample_weight": float(self.current_scenario.get("sample_weight", 1.0)),
                "tracking_expectation": self.current_scenario.get("tracking_expectation", ""),
                "control_mode": self.current_scenario.get("control_mode", "velocity"),
                "disturbance_class": self.current_scenario.get("disturbance_class", "calm"),
                "supervisor_expected_mode": self.current_scenario.get(
                    "supervisor_expected_mode", "unknown"
                ),
                "tuning_eligible": int(bool(self.current_scenario.get("tuning_eligible", True))),
                "capability_limit_reached": int(self._capability_limit_reached),
                "capability_limit_code": self._capability_limit_code,
                "capability_limit_force_n": self._capability_limit_force_n,
                "capability_limit_motor_headroom": self._capability_limit_motor_headroom,
                "capability_limit_tracking_error": self._capability_limit_tracking_error,
                "vehicle": self.vehicle,
                "assignment": self.current_scenario.get("assignment", ""),
                "start_record_time_s": self.trial_started_record_time,
                "end_record_time_s": end,
                "duration_s": max(0.0, end - self.trial_started_record_time),
                "control_rows": self.trial_row_counts["control"],
                "imu_rows": self.trial_row_counts["imu"],
                "state_rows": self.trial_row_counts["state"],
                "aborted": bool(aborted),
                "abort_reason": reason,
            }
        )
        if not aborted:
            self.completed_trials += 1

    def _soft_abort_current_trial(self, reason: str) -> None:
        if self.current_scenario is None or self._trial_soft_aborted:
            return
        self._trial_soft_aborted = True
        self._trial_soft_abort_reason = reason
        self.get_logger().warning(
            f"Soft-aborting scenario {self._scenario_id()}: {reason}"
        )
        self.event_csv.append(
            {
                "wall_time_s": time.time(),
                "record_time_s": self._record_time(),
                "scenario_id": self._scenario_id(),
                "event": "soft_abort",
                "phase": self.phase,
                "detail": reason,
            }
        )
        self._set_phase(self.PHASE_RECOVERY, f"soft abort: {reason}")

    def _abort(self, reason: str) -> None:
        if self.aborted:
            return
        self.aborted = True
        self.abort_reason = reason
        self.exit_code = 2
        self.get_logger().error(reason)
        self._finish_trial(True, reason)
        self.current_scenario = None
        self._set_phase(self.PHASE_DISARM, "abort")
        self._disarm_started = time.monotonic()

    def _write_summary(self) -> None:
        prefix = f"{self.split}_{self.vehicle}"
        summary = {
            "package": "aura_data_acquisition",
            "split": self.split,
            "vehicle": self.vehicle,
            "namespace": self.vehicle_namespace,
            "completed_scenarios": self.completed_trials,
            "soft_aborted_scenarios": self.soft_aborted_trials,
            "assigned_scenarios": self.assigned_scenario_count_total,
            "remaining_scenarios_at_start": len(self.scenarios),
            "resumed": self.resume,
            "aborted": self.aborted,
            "abort_reason": self.abort_reason,
            "command_ack_history": self.command_ack_history,
            "final_vehicle_status": {
                "arming_state": (
                    int(self.latest_status.message.arming_state)
                    if self.latest_status.message is not None else -1
                ),
                "nav_state": (
                    int(self.latest_status.message.nav_state)
                    if self.latest_status.message is not None else -1
                ),
            },
            "rows": {
                "control": self.control_csv.total_rows + len(self.control_csv._buffer),
                "imu": self.imu_csv.total_rows + len(self.imu_csv._buffer),
                "state": self.state_csv.total_rows + len(self.state_csv._buffer),
            },
            "timestamp_integrity": {
                "sensor": {
                    "domain": self._sensor_timestamp_domain,
                    **self._sensor_timestamp_stats,
                },
                "position": {
                    "domain": self._position_timestamp_domain,
                    **self._position_timestamp_stats,
                },
            },
        }
        (self.output_dir / f"{prefix}_control.summary.yaml").write_text(
            yaml.safe_dump(summary, sort_keys=False),
            encoding="utf-8",
        )

    def _close_and_shutdown(self) -> None:
        for writer in (
            self.control_csv,
            self.imu_csv,
            self.state_csv,
            self.event_csv,
            self.trials_csv,
        ):
            writer.close()
        self._write_summary()
        self.phase = self.PHASE_DONE
        if rclpy.ok():
            rclpy.shutdown()

    def _wrench_timer_callback(self) -> None:
        if self.phase in (
            self.PHASE_SETTLE,
            self.PHASE_EVALUATE,
            self.PHASE_RECOVERY,
        ):
            self._publish_wrench()

    def _timer_callback(self) -> None:
        self._tick += 1
        now = time.monotonic()

        if self.phase == self.PHASE_WAIT_READY:
            if self._all_inputs_ready():
                self._capture_takeoff_origin()
                self._set_phase(self.PHASE_PRESTREAM, "PX4 topics are fresh")
            elif now - self.node_started > self.ready_timeout_s:
                self._abort("Timed out waiting for PX4 sensor/state streams")
            return

        publish_divider = max(1, int(round(self.control_hz / self.command_hz)))
        state_divider = max(1, int(round(self.control_hz / self.state_log_hz)))

        if self.phase in (
            self.PHASE_PRESTREAM,
            self.PHASE_ENTER_OFFBOARD,
            self.PHASE_WAIT_PREFLIGHT,
            self.PHASE_ARMING,
            self.PHASE_TAKEOFF,
        ):
            if self._tick % publish_divider == 0:
                self._publish_takeoff_setpoint()

            if not self._all_inputs_ready():
                self._abort("PX4 sensor/state stream became stale before takeoff")
                return

            if self.phase == self.PHASE_PRESTREAM:
                minimum_messages = max(
                    10,
                    int(math.ceil(self.command_hz * self.prestream_seconds)),
                )
                if (
                    self._phase_time() >= self.prestream_seconds
                    and self._prestream_publish_count >= minimum_messages
                ):
                    missing_subscribers = []
                    if self.offboard_publisher.get_subscription_count() == 0:
                        missing_subscribers.append("offboard_control_mode")
                    if self.trajectory_publisher.get_subscription_count() == 0:
                        missing_subscribers.append("trajectory_setpoint")
                    if self.command_publisher.get_subscription_count() == 0:
                        missing_subscribers.append("vehicle_command")
                    if missing_subscribers:
                        self._abort(
                            "PX4 has no DDS subscription for: "
                            + ", ".join(missing_subscribers)
                        )
                        return

                    self._send_vehicle_command(
                        VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                        param1=1.0,
                        param2=6.0,
                    )
                    self._last_vehicle_command = now
                    self._set_phase(
                        self.PHASE_ENTER_OFFBOARD,
                        "Offboard mode requested after setpoint prestream",
                    )

            elif self.phase == self.PHASE_ENTER_OFFBOARD:
                if self._is_offboard():
                    self._set_phase(
                        self.PHASE_WAIT_PREFLIGHT,
                        "Offboard active; waiting for arming checks",
                    )
                else:
                    self._log_readiness_periodically("waiting_offboard")
                    if now - self._last_vehicle_command >= 1.0:
                        self._send_vehicle_command(
                            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                            param1=1.0,
                            param2=6.0,
                        )
                        self._last_vehicle_command = now
                    if self._phase_time() > self.offboard_timeout_s:
                        self._abort(
                            "Offboard mode timeout: " + self._readiness_detail()
                        )

            elif self.phase == self.PHASE_WAIT_PREFLIGHT:
                if self._preflight_ready():
                    self._send_vehicle_command(
                        VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                        param1=1.0,
                    )
                    self._last_vehicle_command = now
                    self._set_phase(
                        self.PHASE_ARMING,
                        "preflight passed; arm requested",
                    )
                else:
                    self._log_readiness_periodically("waiting_preflight")
                    if not self._is_offboard():
                        self._set_phase(
                            self.PHASE_ENTER_OFFBOARD,
                            "Offboard was lost while waiting for preflight",
                        )
                        self._last_vehicle_command = 0.0
                    elif self._phase_time() > self.preflight_timeout_s:
                        self._abort(
                            "Preflight timeout in Offboard: "
                            + self._readiness_detail()
                            + ". Verify the generated px4-rc.params contains "
                            "COM_RC_IN_MODE=4, COM_RCL_EXCEPT=4 and "
                            "NAV_DLL_ACT=0."
                        )

            elif self.phase == self.PHASE_ARMING:
                if self._is_armed():
                    self._set_phase(
                        self.PHASE_TAKEOFF,
                        "armed; climbing to takeoff altitude",
                    )
                else:
                    self._log_readiness_periodically("waiting_arm")
                    arm_result = self._last_ack_result(
                        VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
                    )
                    failed_result = int(
                        getattr(
                            VehicleCommandAck,
                            "VEHICLE_CMD_RESULT_FAILED",
                            4,
                        )
                    )
                    unsupported_result = int(
                        getattr(
                            VehicleCommandAck,
                            "VEHICLE_CMD_RESULT_UNSUPPORTED",
                            3,
                        )
                    )
                    if arm_result in (failed_result, unsupported_result):
                        self._abort(
                            f"Arm command failed result={arm_result}: "
                            + self._readiness_detail()
                        )
                        return

                    if not self._is_offboard():
                        self._set_phase(
                            self.PHASE_ENTER_OFFBOARD,
                            "Offboard was lost while arming",
                        )
                        self._last_vehicle_command = 0.0
                    elif self._preflight_ready() and (
                        now - self._last_vehicle_command >= 1.0
                    ):
                        self._send_vehicle_command(
                            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                            param1=1.0,
                        )
                        self._last_vehicle_command = now
                    elif self._phase_time() > self.arm_timeout_s:
                        self._abort(
                            "Arm timeout: "
                            + self._readiness_detail()
                            + f" arm_ack={self.last_command_ack.get(int(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM), {})}"
                        )

            elif self.phase == self.PHASE_TAKEOFF:
                position = self.latest_position.message
                if not self._is_armed():
                    self._abort(
                        "Vehicle disarmed during takeoff: "
                        + self._readiness_detail()
                    )
                    return
                if not self._is_offboard():
                    self._abort(
                        "Vehicle left Offboard during takeoff: "
                        + self._readiness_detail()
                    )
                    return

                target_z = (
                    self._takeoff_origin[2] - abs(self.takeoff_altitude_m)
                    if self._takeoff_origin is not None
                    else -abs(self.takeoff_altitude_m)
                )
                # Do not start the first identification scenario at only 80%
                # of the requested altitude.  That legacy condition allowed
                # the 2 s settle phase to contain the final 1.6 m of climb,
                # contaminating headroom and vertical-coupling evidence.  Wait
                # until the position controller is close to the hover target
                # and vertical speed has settled.
                reached = (
                    position is not None
                    and abs(float(position.z) - target_z)
                    <= min(self.recenter_vertical_tolerance_m, 0.40)
                    and abs(float(position.vz))
                    <= min(self.recenter_speed_tolerance_m_s, 0.45)
                )
                if reached:
                    self._begin_next_scenario()
                elif self._phase_time() > self.takeoff_timeout_s:
                    position_z = (
                        float(position.z) if position is not None else math.nan
                    )
                    self._abort(
                        "Takeoff altitude timeout: "
                        f"z={position_z:.3f} target_z={target_z:.3f} "
                        + self._readiness_detail()
                    )
            return

        if self.phase in (
            self.PHASE_SETTLE,
            self.PHASE_EVALUATE,
            self.PHASE_RECOVERY,
        ):
            ned_reference = (0.0, 0.0, 0.0, 0.0)
            if self._tick % publish_divider == 0:
                ned_reference = self._publish_scenario_setpoint()
            elif self._control_mode() == "position_hold":
                ned_reference = (0.0, 0.0, 0.0, 0.0)
                self._update_command_derivative((0.0, 0.0, 0.0, 0.0))
            else:
                body = self._current_command_body()
                vn, ve, vd = body_flu_velocity_to_ned(
                    body[0], body[1], body[2], self._yaw()
                )
                ned_reference = (vn, ve, vd, -body[3])
            self._log_control(ned_reference)
            if self._tick % state_divider == 0:
                self._log_state()

            if not self._all_inputs_ready():
                self._abort("PX4 sensor/state stream became stale during scenario")
                return
            if self.current_scenario is None:
                self._abort("Internal error: phase active without scenario")
                return
            if not self._inside_operating_radius():
                self._abort(
                    f"Operating radius exceeded ({self.operating_radius_m:.1f} m)"
                )
                return
            safety = self._safety_violation()
            if safety is not None:
                reason, hard = safety
                if hard:
                    self._abort(reason)
                    return
                if not self._trial_soft_aborted:
                    self._soft_abort_current_trial(reason)
                    return
                # The current trial is already in recovery. Keep enforcing hard
                # limits, but do not let a persistent soft-limit violation block
                # the recovery timeout forever.
            phase_time = self._phase_time()
            if (
                self.phase == self.PHASE_SETTLE
                and phase_time >= float(self.current_scenario["settle_seconds"])
            ):
                self._set_phase(self.PHASE_EVALUATE)
            elif (
                self.phase == self.PHASE_EVALUATE
                and phase_time >= float(self.current_scenario["evaluate_seconds"])
            ):
                self._set_phase(self.PHASE_RECOVERY)
            elif (
                self.phase == self.PHASE_RECOVERY
                and phase_time >= float(self.current_scenario["recovery_seconds"])
            ):
                has_next = self.scenario_index + 1 < len(self.scenarios)
                if self.recenter_between_scenarios and has_next:
                    self._finish_trial(False, "")
                    self.current_scenario = None
                    self._set_phase(self.PHASE_RECENTER, "returning to takeoff hover point")
                else:
                    self._begin_next_scenario()

        elif self.phase == self.PHASE_RECENTER:
            if self._tick % publish_divider == 0:
                self._publish_recenter_setpoint()
            self._log_readiness_periodically("recenter")
            if not self._all_inputs_ready():
                self._abort("PX4 sensor/state stream became stale during recenter")
                return
            if not self._is_armed() or not self._is_offboard():
                self._abort("Vehicle left armed Offboard state during recenter: " + self._readiness_detail())
                return
            if self._recenter_complete():
                self._begin_next_scenario()
            elif self._phase_time() > self.recenter_timeout_s:
                self._abort("Recenter timeout: " + self._readiness_detail())

        elif self.phase == self.PHASE_LANDING:
            if not self._is_armed():
                self.get_logger().info(
                    "Vehicle auto-disarmed during/after landing."
                )
                self._close_and_shutdown()
                return

            if (
                not self._landing_command_sent
                or now - self._last_vehicle_command >= 3.0
            ):
                self._send_land_command()

            self._log_readiness_periodically("landing")

            land_result = self._last_ack_result(
                VehicleCommand.VEHICLE_CMD_NAV_LAND
            )
            if land_result is not None:
                accepted = int(
                    getattr(
                        VehicleCommandAck,
                        "VEHICLE_CMD_RESULT_ACCEPTED",
                        0,
                    )
                )
                in_progress = int(
                    getattr(
                        VehicleCommandAck,
                        "VEHICLE_CMD_RESULT_IN_PROGRESS",
                        5,
                    )
                )
                temporarily_rejected = int(
                    getattr(
                        VehicleCommandAck,
                        "VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED",
                        1,
                    )
                )
                if land_result not in (
                    accepted,
                    in_progress,
                    temporarily_rejected,
                ):
                    self._abort(
                        f"Land command failed result={land_result}: "
                        + self._readiness_detail()
                    )
                    return

            if self._landing_complete():
                self._disarm_started = time.monotonic()
                self._last_vehicle_command = 0.0
                self._set_phase(
                    self.PHASE_DISARM,
                    "landed/near ground; requesting disarm",
                )
            elif self._phase_time() > self.landing_timeout_s:
                self._abort(
                    "Landing timeout: "
                    + self._readiness_detail()
                    + f" land_ack={self.last_command_ack.get(int(VehicleCommand.VEHICLE_CMD_NAV_LAND), {})}"
                )

        elif self.phase == self.PHASE_DISARM:
            if not self._is_armed():
                self.get_logger().info("Vehicle disarmed after landing.")
                self._close_and_shutdown()
                return

            if not self._landing_complete():
                self._landing_started = time.monotonic()
                self._set_phase(
                    self.PHASE_LANDING,
                    "land detector no longer confirms ground; returning to landing",
                )
                return

            if now - self._last_vehicle_command >= 1.0:
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=0.0,
                )
                self._last_vehicle_command = now

            if self._phase_time() > self.disarm_timeout_s:
                self._abort(
                    "Disarm timeout after landing: "
                    + self._readiness_detail()
                    + f" disarm_ack={self.last_command_ack.get(int(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM), {})}"
                )

        if now - self._last_flush >= self.flush_period_s:
            for writer in (
                self.control_csv,
                self.imu_csv,
                self.state_csv,
                self.event_csv,
                self.trials_csv,
            ):
                writer.flush()
            self._last_flush = now


def main() -> None:
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--vehicle", required=True, choices=["A", "B"])
    parser.add_argument("--namespace", required=True)
    parser.add_argument("--target-system", required=True, type=int)
    parser.add_argument("--px4-instance", required=True, type=int)
    parser.add_argument("--uxrce-dds-key", required=True, type=int)
    parser.add_argument("--mav-sys-id", required=True, type=int)
    parser.add_argument("--gz-partition", required=True)
    parser.add_argument("--world-name", required=True)
    parser.add_argument("--entity-name", required=True)
    parser.add_argument("--split", required=True)
    parser.add_argument("--scenario-file", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--control-hz", type=float, default=100.0)
    parser.add_argument("--command-hz", type=float, default=50.0)
    parser.add_argument("--wrench-hz", type=float, default=50.0)
    parser.add_argument("--state-log-hz", type=float, default=50.0)
    parser.add_argument("--takeoff-altitude-m", type=float, default=2.5)
    parser.add_argument("--ready-timeout-s", type=float, default=90.0)
    parser.add_argument("--prestream-seconds", type=float, default=2.0)
    parser.add_argument("--offboard-timeout-s", type=float, default=15.0)
    parser.add_argument("--preflight-timeout-s", type=float, default=60.0)
    parser.add_argument("--arm-timeout-s", type=float, default=20.0)
    parser.add_argument("--takeoff-timeout-s", type=float, default=45.0)
    parser.add_argument("--landing-timeout-s", type=float, default=75.0)
    parser.add_argument("--disarm-timeout-s", type=float, default=15.0)
    parser.add_argument("--buffer-rows", type=int, default=1000)
    parser.add_argument("--flush-period-s", type=float, default=2.0)
    parser.add_argument("--recenter-between-scenarios", type=int, default=1)
    parser.add_argument("--recenter-timeout-s", type=float, default=30.0)
    parser.add_argument("--recenter-horizontal-tolerance-m", type=float, default=0.5)
    parser.add_argument("--recenter-vertical-tolerance-m", type=float, default=0.3)
    parser.add_argument("--recenter-speed-tolerance-m-s", type=float, default=0.35)
    parser.add_argument("--operating-radius-m", type=float, default=35.0)
    parser.add_argument("--hard-max-tilt-deg", type=float, default=60.0)
    parser.add_argument("--soft-max-tilt-deg", type=float, default=48.0)
    parser.add_argument("--hard-max-horizontal-speed-m-s", type=float, default=10.0)
    parser.add_argument("--hard-max-vertical-speed-m-s", type=float, default=4.0)
    parser.add_argument("--minimum-altitude-agl-m", type=float, default=0.8)
    parser.add_argument("--maximum-altitude-agl-m", type=float, default=16.0)
    parser.add_argument("--vibration-highpass-cutoff-hz", type=float, default=5.0)
    parser.add_argument("--vibration-rms-tau-s", type=float, default=0.30)
    parser.add_argument("--derivative-filter-tau-s", type=float, default=0.15)
    parser.add_argument("--vibration-low-band-cutoff-hz", type=float, default=1.2)
    parser.add_argument("--vibration-control-band-cutoff-hz", type=float, default=5.0)
    parser.add_argument("--motor-near-upper-threshold", type=float, default=0.95)
    parser.add_argument(
        "--require-actuator-telemetry",
        type=int,
        choices=[0, 1],
        default=1,
    )
    parser.add_argument(
        "--resume",
        type=int,
        choices=[0, 1],
        default=0,
        help="Append to existing CSV files and skip completed scenario IDs.",
    )
    parser.add_argument(
        "--require-wrench-bridge",
        action=argparse.BooleanOptionalAction,
        default=True,
    )
    args, ros_args = parser.parse_known_args()

    if bool(args.resume):
        scenario_document = load_yaml(Path(args.scenario_file).expanduser().resolve())
        assigned = [
            str(item.get("id", ""))
            for item in scenario_document.get("scenarios", [])
            if str(item.get("assignment", "")).upper()
            in (args.vehicle, "OVERLAP")
        ]
        trials_path = (
            Path(args.output_dir).expanduser().resolve()
            / f"{args.split}_{args.vehicle}_control.trials.csv"
        )
        completed: set[str] = set()
        if trials_path.is_file():
            with trials_path.open("r", newline="", encoding="utf-8") as stream:
                for row in csv.DictReader(stream):
                    if str(row.get("aborted", "")).strip().lower() in {"0", "false", ""}:
                        scenario_id = str(row.get("scenario_id", "")).strip()
                        if scenario_id:
                            completed.add(scenario_id)
        remaining = [scenario_id for scenario_id in assigned if scenario_id not in completed]
        if not remaining:
            print(
                f"AURA_NOTHING_TO_RESUME: "
                f"vehicle={args.vehicle} split={args.split}"
            )
            raise SystemExit(0)
        print(
            f"[RESUME] vehicle={args.vehicle} completed={len(completed)} "
            f"remaining={len(remaining)}"
        )

    rclpy.init(args=[sys.argv[0], *ros_args])
    discovery = Node(
        f"aura_data_acquisition_discovery_{args.vehicle.lower()}",
        namespace=normalize_namespace(args.namespace),
    )
    try:
        topics = resolve_px4_topics(discovery, args.namespace, args.ready_timeout_s)
    except Exception as exc:
        discovery.get_logger().error(str(exc))
        discovery.destroy_node()
        rclpy.shutdown()
        raise SystemExit(2)
    discovery.destroy_node()

    node = DatasetCollector(
        vehicle=args.vehicle,
        vehicle_namespace=args.namespace,
        target_system=args.target_system,
        px4_instance=args.px4_instance,
        uxrce_dds_key=args.uxrce_dds_key,
        mav_sys_id=args.mav_sys_id,
        gz_partition=args.gz_partition,
        world_name=args.world_name,
        entity_name=args.entity_name,
        split=args.split,
        scenario_file=Path(args.scenario_file).expanduser().resolve(),
        output_dir=Path(args.output_dir).expanduser().resolve(),
        topics=topics,
        control_hz=args.control_hz,
        command_hz=args.command_hz,
        wrench_hz=args.wrench_hz,
        state_log_hz=args.state_log_hz,
        takeoff_altitude_m=args.takeoff_altitude_m,
        ready_timeout_s=args.ready_timeout_s,
        prestream_seconds=args.prestream_seconds,
        offboard_timeout_s=args.offboard_timeout_s,
        preflight_timeout_s=args.preflight_timeout_s,
        arm_timeout_s=args.arm_timeout_s,
        takeoff_timeout_s=args.takeoff_timeout_s,
        landing_timeout_s=args.landing_timeout_s,
        disarm_timeout_s=args.disarm_timeout_s,
        buffer_rows=args.buffer_rows,
        flush_period_s=args.flush_period_s,
        require_wrench_bridge=args.require_wrench_bridge,
        recenter_between_scenarios=bool(args.recenter_between_scenarios),
        recenter_timeout_s=args.recenter_timeout_s,
        recenter_horizontal_tolerance_m=args.recenter_horizontal_tolerance_m,
        recenter_vertical_tolerance_m=args.recenter_vertical_tolerance_m,
        recenter_speed_tolerance_m_s=args.recenter_speed_tolerance_m_s,
        operating_radius_m=args.operating_radius_m,
        hard_max_tilt_deg=args.hard_max_tilt_deg,
        soft_max_tilt_deg=args.soft_max_tilt_deg,
        hard_max_horizontal_speed_m_s=args.hard_max_horizontal_speed_m_s,
        hard_max_vertical_speed_m_s=args.hard_max_vertical_speed_m_s,
        minimum_altitude_agl_m=args.minimum_altitude_agl_m,
        maximum_altitude_agl_m=args.maximum_altitude_agl_m,
        vibration_highpass_cutoff_hz=args.vibration_highpass_cutoff_hz,
        vibration_rms_tau_s=args.vibration_rms_tau_s,
        derivative_filter_tau_s=args.derivative_filter_tau_s,
        vibration_low_band_cutoff_hz=args.vibration_low_band_cutoff_hz,
        vibration_control_band_cutoff_hz=args.vibration_control_band_cutoff_hz,
        motor_near_upper_threshold=args.motor_near_upper_threshold,
        require_actuator_telemetry=bool(args.require_actuator_telemetry),
        resume=bool(args.resume),
    )
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    except KeyboardInterrupt:
        node._abort("Interrupted by user")
        node._close_and_shutdown()
    finally:
        exit_code = node.exit_code
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
