from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

from .bounded_log import BoundedLogDrainer
from .common import (
    completed_scenarios,
    load_yaml,
    package_share,
    scenario_counts,
    sha256_file,
    stage_specs,
    subset_scenarios,
    write_json,
    write_yaml,
)
from .cpu_affinity import AffinitySupervisor, build_plan
from .dataset_merge import build_validated_dataset
from .preflight import run_preflight
from .quality_monitor import OnlineQualityMonitor
from .system_profile import SystemProfileManager


class CollectionError(RuntimeError):
    pass


def _apply_wind_override(
    document: dict[str, Any],
    force_n: float | None,
    direction_deg: float | None,
) -> dict[str, Any]:
    if force_n is None and direction_deg is None:
        return document
    for scenario in document.get("scenarios", []):
        event_forces = []
        for event in scenario.get("disturbance", {}).get("events", []):
            vector = [float(value) for value in event.get("force_n", [0.0, 0.0, 0.0])]
            magnitude = force_n if force_n is not None else math.hypot(vector[0], vector[1])
            if direction_deg is None:
                current = math.hypot(vector[0], vector[1])
                if current > 0.0:
                    vector[0] = magnitude * vector[0] / current
                    vector[1] = magnitude * vector[1] / current
            else:
                angle = math.radians(direction_deg)
                vector[0] = magnitude * math.cos(angle)
                vector[1] = magnitude * math.sin(angle)
            vector[2] = 0.0
            event["force_n"] = vector
            event_forces.append(magnitude)
        if event_forces:
            scenario["force_level_n"] = max(event_forces)
    if force_n is not None:
        envelope = document.setdefault("disturbance_envelope", {})
        envelope["configured_maximum_force_n"] = force_n
        envelope["generated_maximum_force_n"] = force_n
    document["runtime_wind_override"] = {
        "force_n": force_n,
        "direction_deg": direction_deg,
    }
    return document


def _apply_motion_override(
    document: dict[str, Any],
    vx_m_s: float | None,
    vy_m_s: float | None,
    yaw_rate_rad_s: float | None,
    settle_s: float | None,
    evaluate_s: float | None,
    recovery_s: float | None,
) -> dict[str, Any]:
    if all(value is None for value in (
        vx_m_s, vy_m_s, yaw_rate_rad_s, settle_s, evaluate_s, recovery_s,
    )):
        return document
    for scenario in document.get("scenarios", []):
        command = scenario.setdefault("command_body_flu", {})
        if vx_m_s is not None:
            command["vx_m_s"] = vx_m_s
        if vy_m_s is not None:
            command["vy_m_s"] = vy_m_s
        if yaw_rate_rad_s is not None:
            command["yaw_rate_rad_s"] = yaw_rate_rad_s
        if vx_m_s is not None or vy_m_s is not None:
            vx = float(command.get("vx_m_s", 0.0))
            vy = float(command.get("vy_m_s", 0.0))
            scenario["command_profiles"] = {}
            scenario["command_profile_kind"] = "constant"
            scenario["command_speed_m_s"] = math.hypot(vx, vy)
            scenario["command_direction_deg"] = math.degrees(
                math.atan2(vy, vx),
            ) % 360.0
        for key, value in (
            ("settle_seconds", settle_s),
            ("evaluate_seconds", evaluate_s),
            ("recovery_seconds", recovery_s),
        ):
            if value is not None:
                scenario[key] = value
    document["runtime_motion_override"] = {
        "vx_m_s": vx_m_s,
        "vy_m_s": vy_m_s,
        "yaw_rate_rad_s": yaw_rate_rad_s,
        "settle_s": settle_s,
        "evaluate_s": evaluate_s,
        "recovery_s": recovery_s,
    }
    return document


VOLATILE_PX4_PARAMETERS = {
    b"COM_FLIGHT_UUID",
    b"LND_FLIGHT_T_HI",
    b"LND_FLIGHT_T_LO",
}


def _px4_parameter_contract(path: Path) -> bytes:
    stable = []
    for line in path.read_bytes().splitlines(keepends=True):
        prefix = line.partition(b"[")[0].split()
        if not prefix or prefix[-1] not in VOLATILE_PX4_PARAMETERS:
            stable.append(line)
    return b"".join(stable)


def _bounded_process(
    command: list[str],
    log_path: Path,
    env: dict[str, str],
    max_log_bytes: int,
    generations: int,
    *,
    cpus: list[int] | None = None,
) -> tuple[subprocess.Popen[bytes], BoundedLogDrainer]:
    def preexec() -> None:
        os.setsid()
        if cpus:
            try:
                os.sched_setaffinity(0, set(cpus))
            except OSError:
                pass
    process = subprocess.Popen(
        command,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        preexec_fn=preexec,
    )
    assert process.stdout is not None
    drainer = BoundedLogDrainer(process.stdout, log_path, max_log_bytes, generations)
    drainer.start()
    return process, drainer


def _run_bounded_wait(
    command: list[str],
    log_path: Path,
    env: dict[str, str],
    max_log_bytes: int,
    generations: int,
    timeout: float,
) -> int:
    process, drainer = _bounded_process(command, log_path, env, max_log_bytes, generations)
    try:
        return process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except OSError:
            pass
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except OSError:
                pass
        return 124
    finally:
        drainer.join(timeout=2)


def _terminate_process(process: subprocess.Popen[bytes], timeout: float = 15.0) -> None:
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except OSError:
        try:
            process.terminate()
        except OSError:
            return
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except OSError:
            pass


def _collector_command(
    vehicle: str,
    stage_split: str,
    scenario_file: Path,
    output_dir: Path,
    config: dict[str, Any],
    resume: bool,
) -> list[str]:
    c = config["collector"]
    if vehicle == "A":
        namespace, target, instance, key = "uav_a", 1, 0, 1
        partition, world, entity = "sim_collect_a", "sim_world_a", "sparrow_6cam_0"
    else:
        namespace, target, instance, key = "uav_b", 2, 1, 2
        partition, world, entity = "sim_collect_b", "sim_world_b", "sparrow_6cam_1"
    return [
        "ros2", "run", "aura_data_acquisition", "collect_vehicle",
        "--vehicle", vehicle,
        "--namespace", namespace,
        "--target-system", str(target),
        "--px4-instance", str(instance),
        "--uxrce-dds-key", str(key),
        "--mav-sys-id", str(target),
        "--gz-partition", partition,
        "--world-name", world,
        "--entity-name", entity,
        "--split", stage_split,
        "--scenario-file", str(scenario_file),
        "--output-dir", str(output_dir),
        "--control-hz", str(config["control_hz"]),
        "--command-hz", str(config["command_hz"]),
        "--wrench-hz", str(config["wrench_hz"]),
        "--state-log-hz", str(config["state_log_hz"]),
        "--takeoff-altitude-m", str(config["takeoff_altitude_m"]),
        "--ready-timeout-s", str(c["ready_timeout_s"]),
        "--prestream-seconds", str(c["prestream_seconds"]),
        "--offboard-timeout-s", str(c["offboard_timeout_s"]),
        "--preflight-timeout-s", str(c["preflight_timeout_s"]),
        "--arm-timeout-s", str(c["arm_timeout_s"]),
        "--takeoff-timeout-s", str(c["takeoff_timeout_s"]),
        "--landing-timeout-s", str(c["landing_timeout_s"]),
        "--disarm-timeout-s", str(c["disarm_timeout_s"]),
        "--buffer-rows", str(c["buffer_rows"]),
        "--flush-period-s", str(c["flush_period_s"]),
        "--recenter-between-scenarios", str(c["recenter_between_scenarios"]),
        "--recenter-timeout-s", str(c["recenter_timeout_s"]),
        "--recenter-horizontal-tolerance-m", str(c["recenter_horizontal_tolerance_m"]),
        "--recenter-vertical-tolerance-m", str(c["recenter_vertical_tolerance_m"]),
        "--recenter-speed-tolerance-m-s", str(c["recenter_speed_tolerance_m_s"]),
        "--operating-radius-m", str(config["operating_radius_m"]),
        "--hard-max-tilt-deg", str(c["hard_max_tilt_deg"]),
        "--soft-max-tilt-deg", str(c["soft_max_tilt_deg"]),
        "--hard-max-horizontal-speed-m-s", str(c["hard_max_horizontal_speed_m_s"]),
        "--hard-max-vertical-speed-m-s", str(c["hard_max_vertical_speed_m_s"]),
        "--minimum-altitude-agl-m", str(c["minimum_altitude_agl_m"]),
        "--maximum-altitude-agl-m", str(c["maximum_altitude_agl_m"]),
        "--motor-near-upper-threshold", str(c["motor_near_upper_threshold"]),
        "--require-actuator-telemetry", str(c["require_actuator_telemetry"]),
        "--resume", "1" if resume else "0",
    ]


class ProgressPrinter:
    def __init__(self) -> None:
        self.last_length = 0

    def show(self, overall: float, stage_index: int, stage_count: int, stage_name: str, stage_percent: float) -> None:
        text = f"AURA {overall:6.2f}% | Stage {stage_index:02d}/{stage_count:02d} {stage_name}: {stage_percent:6.2f}%"
        padding = " " * max(0, self.last_length - len(text))
        print("\r" + text + padding, end="", flush=True)
        self.last_length = len(text)

    def finish_line(self) -> None:
        print()
        self.last_length = 0


def _count_progress(stage_dir: Path, split: str, document: dict[str, Any]) -> tuple[int, int, dict[str, int]]:
    counts = scenario_counts(document)
    completed_by_vehicle: dict[str, int] = {}
    completed_total = 0
    for vehicle in ("A", "B"):
        path = stage_dir / vehicle / f"{split}_{vehicle}_control.trials.csv"
        count = len(completed_scenarios(path))
        completed_by_vehicle[vehicle] = count
        completed_total += count
    return completed_total, counts["total_runs"], completed_by_vehicle


def _start_stack(config: dict[str, Any], env: dict[str, str], stage_dir: Path, q: dict[str, Any]) -> None:
    max_bytes = int(float(q["maximum_process_log_mib"]) * 1024 * 1024)
    generations = int(q["process_log_generations"])
    for attempt in range(2):
        _run_bounded_wait(
            ["ros2", "run", "aura_data_acquisition", "stop_stack.sh"],
            stage_dir / "logs/stop_before.log", env, max_bytes, generations, 45,
        )
        code = _run_bounded_wait(
            ["ros2", "run", "aura_data_acquisition", "start_multivehicle_stack.sh"],
            stage_dir / "logs/stack_start.log", env, max_bytes, generations, 180,
        )
        if code == 0:
            return
        if code != 10 or attempt == 1:
            raise CollectionError(f"PX4/Gazebo stack startup failed with code {code}")
        time.sleep(3)


def _stop_stack(config: dict[str, Any], env: dict[str, str], stage_dir: Path, q: dict[str, Any]) -> None:
    max_bytes = int(float(q["maximum_process_log_mib"]) * 1024 * 1024)
    generations = int(q["process_log_generations"])
    _run_bounded_wait(
        ["ros2", "run", "aura_data_acquisition", "stop_stack.sh"],
        stage_dir / "logs/stack_stop.log", env, max_bytes, generations, 60,
    )


def _capture_px4_parameter_snapshots(runtime_root: Path, stage_dir: Path) -> dict[str, dict[str, Any]]:
    snapshots: dict[str, dict[str, Any]] = {}
    for vehicle in ("A", "B"):
        source = runtime_root / vehicle / "px4-parameters.txt"
        target = stage_dir / vehicle / "px4_parameters.txt"
        if not source.is_file() or source.stat().st_size == 0:
            raise CollectionError(f"Missing full PX4 parameter snapshot for UAV {vehicle}: {source}")
        if target.exists() and _px4_parameter_contract(target) != _px4_parameter_contract(source):
            raise CollectionError(f"PX4 parameter state changed during campaign for UAV {vehicle}")
        if not target.exists():
            shutil.copy2(source, target)
        snapshots[vehicle] = {
            "path": str(target),
            "bytes": target.stat().st_size,
            "sha256": sha256_file(target),
        }
    return snapshots


def collect_campaign(
    config_path: Path,
    scenario_dir: Path,
    thresholds_path: Path,
    signal_map_path: Path,
    profile: str,
    campaign_id: str,
    resume: bool,
    stages_filter: set[str] | None,
    raw_only: bool = False,
) -> tuple[Path, dict[str, Any]]:
    config = load_yaml(config_path)
    thresholds = load_yaml(thresholds_path)
    q = thresholds["online"]
    preflight = run_preflight(
        config_path, scenario_dir, profile, thresholds_path, stages_filter,
    )
    if not preflight["pass"]:
        raise CollectionError("AURA preflight failed; run aura_preflight for details")
    data_root = Path(str(config["data_root"])).expanduser().resolve()
    raw_root = data_root / "raw"
    current_dir = data_root / "current"
    campaign_root = raw_root / campaign_id
    runtime_root = Path(str(config["runtime_root"])).expanduser().resolve()
    base_runtime_root = Path(str(config["stack_runtime_root"])).expanduser().resolve()
    runtime_root.mkdir(parents=True, exist_ok=True)
    campaign_exists = campaign_root.exists()
    if campaign_exists and not resume:
        raise CollectionError(f"Raw campaign exists and is immutable: {campaign_root}; use --resume or a new --campaign-id")
    if resume and not campaign_exists:
        raise CollectionError(f"Cannot resume missing campaign: {campaign_root}")
    campaign_root.mkdir(parents=True, exist_ok=True)
    campaign_config_dir = campaign_root / "config"
    campaign_config_dir.mkdir(exist_ok=True)
    profile_cfg = config["profiles"][profile]
    maximum = int(profile_cfg["maximum_runs_per_vehicle_per_stage"])
    selected_stages = [s for s in stage_specs(config) if not stages_filter or s.id in stages_filter]
    if not selected_stages:
        raise CollectionError("No stages selected")
    requested_stage_ids = [s.id for s in selected_stages]
    campaign_meta_path = campaign_root / "campaign.yaml"
    existing_meta = load_yaml(campaign_meta_path) if resume and campaign_meta_path.is_file() else {}
    if resume:
        if str(existing_meta.get("profile", "")) != profile:
            raise CollectionError(
                f"Resume profile mismatch: existing={existing_meta.get('profile')} requested={profile}"
            )
        if list(existing_meta.get("stages", [])) != requested_stage_ids:
            raise CollectionError(
                f"Resume stage contract mismatch: existing={existing_meta.get('stages')} requested={requested_stage_ids}"
            )
    input_paths = {
        "aura_collection.yaml": config_path,
        "quality_thresholds.yaml": thresholds_path,
        "signal_map.yaml": signal_map_path,
    }
    input_hashes = {name: sha256_file(path) for name, path in input_paths.items()}
    if resume:
        expected_hashes = dict(existing_meta.get("input_hashes", {}))
        if expected_hashes != input_hashes:
            raise CollectionError(
                "Resume configuration hash mismatch. Start a new campaign instead of mixing collection contracts."
            )
    else:
        for name, source in input_paths.items():
            shutil.copy2(source, campaign_config_dir / name)
    scenario_files: dict[str, str] = {}
    stage_documents: dict[str, dict[str, Any]] = {}
    if resume:
        existing_scenarios = dict(existing_meta.get("scenario_files", {}))
        for spec in selected_stages:
            target = Path(str(existing_scenarios.get(spec.id, "")))
            if not target.is_file():
                raise CollectionError(f"Resume scenario snapshot missing for {spec.id}: {target}")
            scenario_files[spec.id] = str(target)
            stage_documents[spec.id] = load_yaml(target)
        campaign_meta = existing_meta
    else:
        for spec in selected_stages:
            source = scenario_dir / spec.scenario_file
            document = subset_scenarios(load_yaml(source), maximum)
            force_text = os.environ.get("AURA_WIND_FORCE_N")
            direction_text = os.environ.get("AURA_WIND_DIRECTION_DEG")
            document = _apply_wind_override(
                document,
                float(force_text) if force_text is not None else None,
                float(direction_text) if direction_text is not None else None,
            )
            motion_values = [
                os.environ.get(name) for name in (
                    "AURA_VX_OVERRIDE_M_S",
                    "AURA_VY_OVERRIDE_M_S",
                    "AURA_YAW_RATE_OVERRIDE_RAD_S",
                    "AURA_SETTLE_OVERRIDE_S",
                    "AURA_EVALUATE_OVERRIDE_S",
                    "AURA_RECOVERY_OVERRIDE_S",
                )
            ]
            document = _apply_motion_override(
                document,
                *(float(value) if value is not None else None
                  for value in motion_values),
            )
            target = campaign_config_dir / spec.scenario_file
            write_yaml(target, document)
            scenario_files[spec.id] = str(target)
            stage_documents[spec.id] = document
        campaign_meta = {
            "campaign_id": campaign_id,
            "profile": profile,
            "created_utc": time.strftime("%Y-%m-%dT%H%M%SZ", time.gmtime()),
            "source_policy": "single_source_overwrite",
            "model_name": config["model_name"],
            "px4_sim_model": config["px4_sim_model"],
            "frozen_system_identity": {
                "px4_binary_sha256": sha256_file(
                    Path(str(config["px4_dir"])) / "build/px4_sitl_default/bin/px4"
                ),
                "vehicle_model_sdf_sha256": sha256_file(
                    Path(str(config["px4_dir"]))
                    / "Tools/simulation/gz/models/sparrow_6cam/model.sdf"
                ),
                "vehicle_mass_kg": config["vehicle_mass_kg"],
                "payload_mass_kg": config["payload_mass_kg"],
                "sensor_calibration_policy": config["sensor_calibration_policy"],
                "expected_timestamp_domain": config["expected_timestamp_domain"],
                "coordinate_frame_contract": config["coordinate_frame_contract"],
                "control_hz": config["control_hz"],
                "command_hz": config["command_hz"],
                "wrench_hz": config["wrench_hz"],
                "state_log_hz": config["state_log_hz"],
            },
            "wind_only": True,
            "vibration_used": False,
            "input_hashes": input_hashes,
            "scenario_files": scenario_files,
            "stages": requested_stage_ids,
        }
        write_yaml(campaign_meta_path, campaign_meta)
    total_expected = sum(scenario_counts(stage_documents[s.id])["total_runs"] for s in selected_stages)
    base_env = dict(os.environ)
    base_env.update({
        "ROS_DOMAIN_ID": str(config["ros_domain_id"]),
        "AURA_DOMAIN_ID": str(config["ros_domain_id"]),
        "PX4_DIR": str(config["px4_dir"]),
        "PX4_AUTOPILOT_DIR": str(config["px4_dir"]),
        "AURA_RUNTIME_ROOT": str(base_runtime_root),
        "AURA_MODEL_NAME": "sparrow_6cam",
        "PX4_MODEL": "gz_sparrow_6cam",
        "AURA_VEHICLE_MODEL_SDF": str(
            Path(str(config["px4_dir"]))
            / "Tools/simulation/gz/models/sparrow_6cam/model.sdf"
        ),
        "AURA_EXPECTED_TIMESTAMP_DOMAIN": str(config["expected_timestamp_domain"]),
        "AURA_PAYLOAD_MASS_KG": str(config["payload_mass_kg"]),
        "AURA_SENSOR_CALIBRATION_POLICY": str(config["sensor_calibration_policy"]),
        "AURA_COORDINATE_FRAME_CONTRACT": str(config["coordinate_frame_contract"]),
        "AURA_STARTUP_OUTPUT": "none",
        "AURA_CANDIDATE_HASH": "AURA_DATA_COLLECTION_NO_MODEL",
        "AURA_RUNTIME_MODE_SPEC_VERSION": "AURA_HOVER_MOVING_CURRENT",
        "AURA_FAILSAFE_POLICY_VERSION": "AURA_FAIL_CLOSED_CURRENT",
        "AURA_SOLVE_FRAME": "body_flu",
        "AURA_SOLVE_FRAME_SEMANTICS": "instantaneous_xy_command_wind_only",
    })
    power = SystemProfileManager(runtime_root / "system_profile_state.json")
    power_state = power.enable_performance()
    write_json(campaign_root / "system_profile_start.json", power_state)
    if bool(config.get("require_performance_profile", True)) and not power_state.get("performance_enabled"):
        power.restore()
        raise CollectionError("Cannot enable performance power profile. Install/enable powerprofilesctl or passwordless cpupower.")
    printer = ProgressPrinter()
    stage_results: list[dict[str, Any]] = []
    try:
        for stage_index, spec in enumerate(selected_stages, start=1):
            document = stage_documents[spec.id]
            stage_dir = campaign_root / spec.id
            stage_dir.mkdir(parents=True, exist_ok=True)
            for vehicle in ("A", "B"):
                (stage_dir / vehicle).mkdir(exist_ok=True)
            current_completed, stage_expected, _ = _count_progress(stage_dir, spec.output_split, document)
            if resume and current_completed >= stage_expected:
                continue
            stage_env = dict(base_env)
            stage_env["AURA_SESSION_ID"] = f"{campaign_id}-{spec.id}"
            _start_stack(config, stage_env, stage_dir, q)
            parameter_snapshots = _capture_px4_parameter_snapshots(
                base_runtime_root, stage_dir,
            )
            snapshots_by_stage = campaign_meta.setdefault(
                "px4_parameter_snapshots_by_stage", {}
            )
            if snapshots_by_stage.get(spec.id) != parameter_snapshots:
                snapshots_by_stage[spec.id] = parameter_snapshots
                write_yaml(campaign_meta_path, campaign_meta)
            affinity = AffinitySupervisor(base_runtime_root, runtime_root)
            affinity.start()
            plan = affinity.plan
            max_bytes = int(float(q["maximum_process_log_mib"]) * 1024 * 1024)
            generations = int(q["process_log_generations"])
            processes: dict[str, subprocess.Popen[bytes]] = {}
            drainers: list[BoundedLogDrainer] = []
            try:
                for vehicle, cpus in (("A", plan.collector_a), ("B", plan.collector_b)):
                    command = _collector_command(
                        vehicle, spec.output_split, Path(scenario_files[spec.id]),
                        stage_dir / vehicle, config, resume,
                    )
                    env = dict(stage_env)
                    env["GZ_PARTITION"] = "sim_collect_a" if vehicle == "A" else "sim_collect_b"
                    env["AURA_PX4_PARAMETER_OVERRIDE_PATH"] = str(
                        base_runtime_root / vehicle / "px4-rc.params"
                    )
                    env["AURA_PX4_PARAMETER_SNAPSHOT_PATH"] = parameter_snapshots[vehicle]["path"]
                    process, drainer = _bounded_process(
                        command, stage_dir / f"logs/collector_{vehicle}.log",
                        env, max_bytes, generations, cpus=cpus,
                    )
                    processes[vehicle] = process
                    drainers.append(drainer)
                    pid_path = base_runtime_root / vehicle / "collector_group.pid"
                    pid_path.parent.mkdir(parents=True, exist_ok=True)
                    pid_path.write_text(str(process.pid), encoding="utf-8")
                monitor = OnlineQualityMonitor(stage_dir, spec.output_split, thresholds, campaign_root, affinity)
                while True:
                    statuses = {vehicle: process.poll() for vehicle, process in processes.items()}
                    completed, expected, _ = _count_progress(stage_dir, spec.output_split, document)
                    stage_percent = 100.0 * completed / expected if expected else 100.0
                    overall_completed = 0
                    for progress_spec in selected_stages:
                        done, _, _ = _count_progress(campaign_root / progress_spec.id, progress_spec.output_split, stage_documents[progress_spec.id])
                        overall_completed += done
                    overall_percent = 100.0 * overall_completed / total_expected if total_expected else 100.0
                    printer.show(overall_percent, stage_index, len(selected_stages), spec.id, stage_percent)
                    quality = monitor.poll()
                    if quality.get("hard_failure"):
                        raise CollectionError(f"Online data quality failed: {quality['hard_failure']}")
                    if all(status is not None for status in statuses.values()):
                        bad = {vehicle: status for vehicle, status in statuses.items() if status != 0}
                        if bad:
                            raise CollectionError(f"Collector exit failure: {bad}")
                        break
                    if any(status not in (None, 0) for status in statuses.values()):
                        raise CollectionError(f"Collector stopped early: {statuses}")
                    time.sleep(float(config["progress_interval_s"]))
                quality_final = monitor.final_report()
                completed, expected, by_vehicle = _count_progress(stage_dir, spec.output_split, document)
                if completed != expected:
                    raise CollectionError(f"Stage incomplete: {completed}/{expected}")
                stage_result = {
                    "stage": spec.id,
                    "completed": completed,
                    "expected": expected,
                    "vehicles": by_vehicle,
                    "quality": quality_final,
                    "collector_exit": {vehicle: process.returncode for vehicle, process in processes.items()},
                }
                write_json(stage_dir / "stage_result.json", stage_result)
                stage_results.append(stage_result)
            finally:
                for process in processes.values():
                    _terminate_process(process)
                for drainer in drainers:
                    drainer.join(timeout=2)
                for vehicle in ("A", "B"):
                    try:
                        (base_runtime_root / vehicle / "collector_group.pid").unlink()
                    except FileNotFoundError:
                        pass
                affinity.stop()
                affinity.join(timeout=5)
                _stop_stack(config, stage_env, stage_dir, q)
        if raw_only:
            campaign_result = {
                "campaign_id": campaign_id,
                "campaign_root": str(campaign_root),
                "raw_only": True,
                "stages": stage_results,
            }
            write_json(campaign_root / "campaign_result.json", campaign_result)
            printer.finish_line()
            return campaign_root, campaign_result
        printer.show(100.0, len(selected_stages), len(selected_stages), "MERGE_AND_VALIDATE", 100.0)
        summary, validation = build_validated_dataset(
            campaign_root, current_dir, config_path, signal_map_path,
            scenario_dir, thresholds_path, profile,
            overwrite=bool(config.get("current_overwrite", True)),
        )
        campaign_result = {
            "campaign_id": campaign_id,
            "campaign_root": str(campaign_root),
            "current_dir": str(current_dir),
            "stages": stage_results,
            "merge": summary,
            "validation": validation,
        }
        write_json(campaign_root / "campaign_result.json", campaign_result)
        printer.finish_line()
        if not validation["pass"]:
            failed = validation.get("failed_required_checks", [])
            detail = "; ".join(f"{item['id']}={item['evidence']}" for item in failed[:12])
            raise CollectionError(
                "Final dataset validation failed; data/current was left unchanged"
                + (f" | {detail}" if detail else "")
            )
        return campaign_root, campaign_result
    finally:
        try:
            _stop_stack(config, base_env, campaign_root, q)
        except Exception:
            pass
        restore = power.restore()
        write_json(campaign_root / "system_profile_restore.json", restore)
        printer.finish_line()


def main() -> None:
    parser = argparse.ArgumentParser(description="Collect AURA (Adaptive UAV Wind Recognition and Attenuation) wind-only data with two Sparrow 6CAM UAVs.")
    parser.add_argument("--config", default=str(package_share() / "config/aura_collection.yaml"))
    parser.add_argument("--scenario-dir", default=str(package_share() / "scenarios"))
    parser.add_argument("--thresholds", default=str(package_share() / "config/quality_thresholds.yaml"))
    parser.add_argument("--signal-map", default=str(package_share() / "config/signal_map.yaml"))
    parser.add_argument("--profile", choices=["smoke", "core", "full"], default="full")
    parser.add_argument("--campaign-id", default="")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--stages", nargs="*", default=None)
    parser.add_argument("--raw-only", action="store_true")
    args = parser.parse_args()
    campaign_id = args.campaign_id or time.strftime("aura-%Y%m%dT%H%M%SZ", time.gmtime())
    try:
        root, result = collect_campaign(
            Path(args.config).expanduser().resolve(),
            Path(args.scenario_dir).expanduser().resolve(),
            Path(args.thresholds).expanduser().resolve(),
            Path(args.signal_map).expanduser().resolve(),
            args.profile,
            campaign_id,
            args.resume,
            set(args.stages) if args.stages else None,
            args.raw_only,
        )
    except KeyboardInterrupt:
        print("\nAURA_COLLECTION_INTERRUPTED", file=sys.stderr)
        raise SystemExit(130)
    except Exception as exc:
        print(f"\nAURA_COLLECTION_FAILED: {exc}", file=sys.stderr)
        raise SystemExit(2)
    print(f"AURA_COLLECTION_PASS: {root}")
    if result.get("raw_only"):
        print("DATASET_CURRENT_UNCHANGED")
    else:
        print(f"DATASET_CURRENT: {result['current_dir']}")


if __name__ == "__main__":
    main()
