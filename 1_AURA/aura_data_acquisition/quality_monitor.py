from __future__ import annotations

import csv
import math
import os
import shutil
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .common import directory_size_bytes, finite, gib, percentile, write_json


class IncrementalCsvTail:
    def __init__(self, path: Path) -> None:
        self.path = path
        self.offset = 0
        self.header: list[str] | None = None
        self.partial = b""

    def poll(self) -> list[dict[str, str]]:
        if not self.path.is_file():
            return []
        size = self.path.stat().st_size
        if size < self.offset:
            self.offset = 0
            self.header = None
            self.partial = b""
        with self.path.open("rb") as stream:
            stream.seek(self.offset)
            chunk = stream.read()
            self.offset = stream.tell()
        if not chunk:
            return []
        data = self.partial + chunk
        lines = data.split(b"\n")
        self.partial = lines.pop() if lines else b""
        text_lines = [line.decode("utf-8", errors="replace") for line in lines if line]
        if not text_lines:
            return []
        if self.header is None:
            self.header = next(csv.reader([text_lines.pop(0)]))
        if not text_lines:
            return []
        reader = csv.DictReader(text_lines, fieldnames=self.header)
        return [dict(row) for row in reader]


@dataclass
class StreamStats:
    timestamps_us: deque[int] = field(default_factory=lambda: deque(maxlen=10000))
    nonfinite: int = 0
    total: int = 0
    reverse: int = 0
    duplicate: int = 0
    command_ages_s: deque[float] = field(default_factory=lambda: deque(maxlen=5000))
    actuator_fresh: deque[int] = field(default_factory=lambda: deque(maxlen=5000))
    hard_saturation: deque[int] = field(default_factory=lambda: deque(maxlen=5000))
    last_row_wall: float = 0.0
    current_scenario: str = ""

    def reset_window(self, scenario_id: str) -> None:
        # Online gates are evaluated per scenario. Do not carry a duplicate,
        # reverse timestamp or non-finite count from the previous scenario.
        self.timestamps_us.clear()
        self.command_ages_s.clear()
        self.actuator_fresh.clear()
        self.hard_saturation.clear()
        self.nonfinite = 0
        self.total = 0
        self.reverse = 0
        self.duplicate = 0
        self.last_row_wall = 0.0
        self.current_scenario = scenario_id

    def add_timestamp(self, value: Any) -> None:
        try:
            ts = int(float(value))
        except (TypeError, ValueError):
            self.nonfinite += 1
            return
        if self.timestamps_us:
            previous = self.timestamps_us[-1]
            if ts < previous:
                # True clock reversal / out-of-order sample. Keep the last
                # monotonic timestamp so one bad row does not cause a cascade.
                self.reverse += 1
                return
            if ts == previous:
                # PX4 state caches can legitimately be read more than once by
                # a faster logger. This is a repeated sample, not time reversal.
                self.duplicate += 1
                return
        self.timestamps_us.append(ts)

    def rate_hz(self) -> float:
        if len(self.timestamps_us) < 2:
            return float("nan")
        dt = (self.timestamps_us[-1] - self.timestamps_us[0]) * 1e-6
        return (len(self.timestamps_us) - 1) / dt if dt > 0 else float("nan")

    def max_gap_ms(self) -> float:
        if len(self.timestamps_us) < 2:
            return float("nan")
        values = list(self.timestamps_us)
        return max((b - a) * 1e-3 for a, b in zip(values, values[1:]))


class CpuSampler:
    def __init__(self) -> None:
        self.previous: dict[str, tuple[int, int]] = {}

    def sample(self) -> dict[str, float]:
        current: dict[str, tuple[int, int]] = {}
        with Path("/proc/stat").open("r", encoding="utf-8") as stream:
            for line in stream:
                if not line.startswith("cpu"):
                    break
                fields = line.split()
                name = fields[0]
                if name == "cpu" or not name[3:].isdigit():
                    continue
                values = [int(v) for v in fields[1:]]
                idle = values[3] + (values[4] if len(values) > 4 else 0)
                total = sum(values)
                current[name] = (idle, total)
        result: dict[str, float] = {}
        for name, (idle, total) in current.items():
            if name in self.previous:
                old_idle, old_total = self.previous[name]
                dtotal = total - old_total
                didle = idle - old_idle
                if dtotal > 0:
                    result[name] = 100.0 * (1.0 - didle / dtotal)
        self.previous = current
        return result


@dataclass
class VehicleQuality:
    control: StreamStats = field(default_factory=StreamStats)
    imu: StreamStats = field(default_factory=StreamStats)
    first_data_wall: float = 0.0
    bad_windows: int = 0
    last_reasons: list[str] = field(default_factory=list)


class OnlineQualityMonitor:
    def __init__(
        self,
        stage_dir: Path,
        split: str,
        thresholds: dict[str, Any],
        campaign_root: Path,
        affinity_supervisor: Any | None = None,
    ) -> None:
        self.stage_dir = stage_dir
        self.split = split
        self.thresholds = thresholds["online"]
        self.campaign_root = campaign_root
        self.affinity_supervisor = affinity_supervisor
        self.started_wall = time.monotonic()
        self.vehicles: dict[str, VehicleQuality] = {"A": VehicleQuality(), "B": VehicleQuality()}
        self.tails: dict[tuple[str, str], IncrementalCsvTail] = {}
        for vehicle in ("A", "B"):
            prefix = f"{split}_{vehicle}_control"
            self.tails[(vehicle, "control")] = IncrementalCsvTail(stage_dir / vehicle / f"{prefix}.csv")
            self.tails[(vehicle, "imu")] = IncrementalCsvTail(stage_dir / vehicle / f"{prefix}.imu.csv")
        self.cpu = CpuSampler()
        self.high_cpu_windows = 0
        self.last_snapshot: dict[str, Any] = {}
        self.hard_failure: str = ""
        self._last_size_scan_wall = 0.0
        self._cached_campaign_gib = 0.0
        self._cached_stage_gib = 0.0

    @staticmethod
    def _boolean(row: dict[str, str], key: str) -> int:
        return int(str(row.get(key, "")).strip().lower() in {"1", "true", "yes"})

    def _ingest_control(self, vehicle: str, rows: list[dict[str, str]]) -> None:
        stats = self.vehicles[vehicle].control
        critical = (
            "record_time_s", "px4_timestamp_us", "vx_ref_body_flu_m_s",
            "vy_ref_body_flu_m_s", "vx_meas_body_flu_m_s",
            "vy_meas_body_flu_m_s", "x_m", "y_m",
        )
        for row in rows:
            scenario_id = str(row.get("scenario_id", ""))
            if scenario_id and scenario_id != stats.current_scenario:
                stats.reset_window(scenario_id)
            stats.total += 1
            if any(not finite(row.get(key)) for key in critical):
                stats.nonfinite += 1
            stats.add_timestamp(row.get("px4_timestamp_us"))
            if finite(row.get("command_age_s")):
                stats.command_ages_s.append(float(row["command_age_s"]))
            stats.actuator_fresh.append(self._boolean(row, "actuator_telemetry_fresh"))
            stats.hard_saturation.append(self._boolean(row, "allocator_hard_saturation"))
            stats.last_row_wall = time.monotonic()
            if not self.vehicles[vehicle].first_data_wall:
                self.vehicles[vehicle].first_data_wall = stats.last_row_wall

    def _ingest_imu(self, vehicle: str, rows: list[dict[str, str]]) -> None:
        stats = self.vehicles[vehicle].imu
        critical = (
            "timestamp_sample_us", "gyro_x_rad_s", "gyro_y_rad_s",
            "gyro_z_rad_s", "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
        )
        for row in rows:
            scenario_id = str(row.get("scenario_id", ""))
            if scenario_id and scenario_id != stats.current_scenario:
                stats.reset_window(scenario_id)
            stats.total += 1
            if any(not finite(row.get(key)) for key in critical):
                stats.nonfinite += 1
            stats.add_timestamp(row.get("timestamp_sample_us"))
            stats.last_row_wall = time.monotonic()

    def _vehicle_reasons(self, vehicle: str) -> list[str]:
        v = self.vehicles[vehicle]
        now = time.monotonic()
        reasons: list[str] = []
        first_timeout = float(self.thresholds["first_data_timeout_seconds"])
        if not v.first_data_wall:
            if now - self.started_wall > first_timeout:
                reasons.append("no_control_data")
            return reasons
        if now - v.first_data_wall < float(self.thresholds["warmup_seconds_after_first_row"]):
            return reasons
        # Control data without any native IMU sample is a hard data-quality failure.
        # Do not continue collecting a campaign that cannot train/validate wind dynamics.
        if v.imu.total == 0:
            reasons.append("no_imu_data")
        if now - v.control.last_row_wall > float(self.thresholds["file_stall_timeout_seconds"]):
            reasons.append("control_stalled")
        if v.imu.last_row_wall and now - v.imu.last_row_wall > float(self.thresholds["file_stall_timeout_seconds"]):
            reasons.append("imu_stalled")
        control_hz = v.control.rate_hz()
        imu_hz = v.imu.rate_hz()
        if math.isfinite(control_hz) and control_hz < float(self.thresholds["control_min_hz"]):
            reasons.append(f"control_rate={control_hz:.1f}")
        if math.isfinite(imu_hz) and imu_hz < float(self.thresholds["imu_min_hz"]):
            reasons.append(f"imu_rate={imu_hz:.1f}")
        control_gap = v.control.max_gap_ms()
        imu_gap = v.imu.max_gap_ms()
        if math.isfinite(control_gap) and control_gap > float(self.thresholds["control_max_gap_ms"]):
            reasons.append(f"control_gap_ms={control_gap:.1f}")
        if math.isfinite(imu_gap) and imu_gap > float(self.thresholds["imu_max_gap_ms"]):
            reasons.append(f"imu_gap_ms={imu_gap:.1f}")
        if v.control.reverse + v.imu.reverse > int(self.thresholds["timestamp_reverse_count_max"]):
            reasons.append("timestamp_reverse")
        nonfinite = v.control.nonfinite + v.imu.nonfinite
        total = v.control.total + v.imu.total
        if total and nonfinite / total > float(self.thresholds["nonfinite_fraction_max"]):
            reasons.append("nonfinite")
        # `command_age_s` from aura_data_acquisition is the time since
        # the last *significant command change*. It is intentionally large in
        # steady Hover and must never be interpreted as command transport age.
        # File-stall and sample-timestamp gates above cover stream freshness.
        if v.control.actuator_fresh:
            fraction = sum(v.control.actuator_fresh) / len(v.control.actuator_fresh)
            if fraction < float(self.thresholds["actuator_fresh_fraction_min"]):
                reasons.append(f"actuator_fresh={fraction:.3f}")
        if v.control.hard_saturation:
            fraction = sum(v.control.hard_saturation) / len(v.control.hard_saturation)
            if fraction > float(self.thresholds["hard_saturation_fraction_max"]):
                reasons.append(f"hard_saturation={fraction:.4f}")
        return reasons

    def poll(self) -> dict[str, Any]:
        for vehicle in ("A", "B"):
            self._ingest_control(vehicle, self.tails[(vehicle, "control")].poll())
            self._ingest_imu(vehicle, self.tails[(vehicle, "imu")].poll())
        disk = shutil.disk_usage(self.campaign_root)
        now = time.monotonic()
        if now - self._last_size_scan_wall >= 10.0:
            self._cached_campaign_gib = gib(directory_size_bytes(self.campaign_root))
            self._cached_stage_gib = gib(directory_size_bytes(self.stage_dir))
            self._last_size_scan_wall = now
        campaign_gib = self._cached_campaign_gib
        stage_gib = self._cached_stage_gib
        global_reasons: list[str] = []
        if gib(disk.free) < float(self.thresholds["minimum_free_gib"]):
            global_reasons.append(f"free_disk_gib={gib(disk.free):.1f}")
        if campaign_gib > float(self.thresholds["maximum_campaign_raw_gib"]):
            global_reasons.append(f"campaign_size_gib={campaign_gib:.1f}")
        if stage_gib > float(self.thresholds["maximum_stage_raw_gib"]):
            global_reasons.append(f"stage_size_gib={stage_gib:.1f}")
        cpu = self.cpu.sample()
        max_cpu = max(cpu.values(), default=0.0)
        if max_cpu >= float(self.thresholds["cpu_core_expand_percent"]):
            self.high_cpu_windows += 1
        else:
            self.high_cpu_windows = max(0, self.high_cpu_windows - 1)
        if (
            self.affinity_supervisor is not None
            and self.high_cpu_windows >= int(self.thresholds["cpu_expand_after_windows"])
        ):
            self.affinity_supervisor.expand_heavy_pools()
        vehicle_reasons: dict[str, list[str]] = {}
        hard = list(global_reasons)
        for vehicle in ("A", "B"):
            reasons = self._vehicle_reasons(vehicle)
            vehicle_reasons[vehicle] = reasons
            state = self.vehicles[vehicle]
            if reasons:
                state.bad_windows += 1
            else:
                state.bad_windows = 0
            state.last_reasons = reasons
            if state.bad_windows >= int(self.thresholds["consecutive_bad_windows_to_abort"]):
                hard.extend(f"{vehicle}:{reason}" for reason in reasons)
        if hard and not self.hard_failure:
            self.hard_failure = "; ".join(hard)
        snapshot = {
            "time_monotonic": time.monotonic(),
            "quality": "FAIL" if self.hard_failure else "PASS",
            "hard_failure": self.hard_failure,
            "vehicle_reasons": vehicle_reasons,
            "disk_free_gib": gib(disk.free),
            "campaign_size_gib": campaign_gib,
            "stage_size_gib": stage_gib,
            "max_core_cpu_percent": max_cpu,
            "vehicles": {
                vehicle: {
                    "control_rows_seen": self.vehicles[vehicle].control.total,
                    "imu_rows_seen": self.vehicles[vehicle].imu.total,
                    "control_rate_hz": self.vehicles[vehicle].control.rate_hz(),
                    "imu_rate_hz": self.vehicles[vehicle].imu.rate_hz(),
                    "timestamp_reverse": self.vehicles[vehicle].control.reverse + self.vehicles[vehicle].imu.reverse,
                    "timestamp_duplicate": self.vehicles[vehicle].control.duplicate + self.vehicles[vehicle].imu.duplicate,
                    "command_change_age_p99_s": (
                        percentile(self.vehicles[vehicle].control.command_ages_s, 0.99)
                        if self.vehicles[vehicle].control.command_ages_s else None
                    ),
                    "nonfinite": self.vehicles[vehicle].control.nonfinite + self.vehicles[vehicle].imu.nonfinite,
                }
                for vehicle in ("A", "B")
            },
        }
        self.last_snapshot = snapshot
        write_json(self.stage_dir / "online_quality_status.json", snapshot)
        return snapshot

    def final_report(self) -> dict[str, Any]:
        snapshot = self.poll()
        write_json(self.stage_dir / "online_quality_final.json", snapshot)
        return snapshot
