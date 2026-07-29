from __future__ import annotations

import hashlib
import json
import math
import os
import time
from pathlib import Path
from typing import Any, Iterable

try:
    import yaml
except ModuleNotFoundError:  # Development fallback; ROS package depends on PyYAML.
    class _YamlCompatibility:
        @staticmethod
        def safe_load(stream: Any) -> Any:
            text = stream.read() if hasattr(stream, "read") else str(stream)
            return json.loads(text)

    yaml = _YamlCompatibility()


def normalize_namespace(value: str) -> str:
    return value.strip().strip("/")


def absolute_topic(namespace: str, relative_topic: str) -> str:
    ns = normalize_namespace(namespace)
    rel = relative_topic.strip().lstrip("/")
    return f"/{ns}/{rel}" if ns else f"/{rel}"


def load_yaml(path: str | os.PathLike[str]) -> dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Expected YAML mapping in {path}")
    return data


def find_package_share(package_name: str) -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory(package_name))


def resolve_topic(
    node: Any,
    namespace: str,
    relative_prefix: str,
    timeout_s: float = 15.0,
) -> str:
    """Resolve an exact or version-suffixed PX4 topic from the ROS graph."""
    expected = absolute_topic(namespace, relative_prefix)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        names = sorted(name for name, _types in node.get_topic_names_and_types())
        if expected in names:
            return expected
        candidates = [
            name
            for name in names
            if name == expected or name.startswith(expected + "_v")
        ]
        if candidates:
            return candidates[0]
        time.sleep(0.2)
    return expected


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def vector_norm(values: Iterable[float]) -> float:
    return math.sqrt(sum(float(value) ** 2 for value in values))


def quaternion_to_rpy(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    """Quaternion to roll, pitch, yaw using the PX4 NED attitude convention."""
    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)

    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(clamp(sin_pitch, -1.0, 1.0))

    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)
    return roll, pitch, yaw


def quaternion_to_yaw(w: float, x: float, y: float, z: float) -> float:
    return quaternion_to_rpy(w, x, y, z)[2]


def body_flu_velocity_to_ned(
    vx_fwd: float,
    vy_left: float,
    vz_up: float,
    yaw_ned: float,
) -> tuple[float, float, float]:
    """Convert BODY-FLU translational velocity to NED."""
    north = math.cos(yaw_ned) * vx_fwd + math.sin(yaw_ned) * vy_left
    east = math.sin(yaw_ned) * vx_fwd - math.cos(yaw_ned) * vy_left
    down = -vz_up
    return north, east, down


def ned_velocity_to_body_flu(
    north: float,
    east: float,
    down: float,
    yaw_ned: float,
) -> tuple[float, float, float]:
    """Convert NED translational velocity to BODY-FLU."""
    vx_fwd = math.cos(yaw_ned) * north + math.sin(yaw_ned) * east
    vy_left = math.sin(yaw_ned) * north - math.cos(yaw_ned) * east
    vz_up = -down
    return vx_fwd, vy_left, vz_up


def sparrow_visual_velocity_to_body_flu(
    vx_forward: float,
    vy_left: float,
    vz_up: float,
    yaw_rate: float,
) -> tuple[float, float, float, float]:
    """Map Sparrow's camera-defined visual front to its PX4 body frame."""
    return vy_left, -vx_forward, vz_up, yaw_rate


def moving_yaw_targets(
    scenario: dict, yaw_rate_flu: float,
) -> tuple[float, float]:
    yaw = scenario.get("yaw_ned_rad")
    if yaw is None:
        return math.nan, -yaw_rate_flu
    yaw = float(yaw)
    if not math.isfinite(yaw):
        raise ValueError("yaw_ned_rad must be finite")
    return yaw, math.nan


def cross_track_corrected_ned_velocity(
    north: float,
    east: float,
    position_north: float,
    position_east: float,
    origin_north: float,
    origin_east: float,
    gain_s_inv: float,
    maximum_correction_m_s: float,
) -> tuple[float, float]:
    speed = math.hypot(north, east)
    if speed <= 1.0e-9:
        return north, east
    normal = -east / speed, north / speed
    error = (
        (position_north - origin_north) * normal[0]
        + (position_east - origin_east) * normal[1]
    )
    correction = clamp(
        -gain_s_inv * error,
        -maximum_correction_m_s,
        maximum_correction_m_s,
    )
    return north + correction * normal[0], east + correction * normal[1]


def body_flu_vector_to_enu(
    x_fwd: float,
    y_left: float,
    z_up: float,
    yaw_ned: float,
) -> tuple[float, float, float]:
    """Rotate a BODY-FLU vector into Gazebo world ENU."""
    north, east, down = body_flu_velocity_to_ned(
        x_fwd, y_left, z_up, yaw_ned
    )
    return east, north, -down


def enu_vector_to_body_flu(
    east: float,
    north: float,
    up: float,
    yaw_ned: float,
) -> tuple[float, float, float]:
    """Rotate a Gazebo world ENU vector into BODY-FLU."""
    return ned_velocity_to_body_flu(north, east, -up, yaw_ned)


# Backward-compatible alias used by the collector.
body_flu_force_to_enu = body_flu_vector_to_enu


def smooth_step_gain(
    elapsed_s: float,
    start_s: float,
    duration_s: float,
    rise_s: float,
    fall_s: float,
) -> float:
    if elapsed_s < start_s or duration_s <= 0.0:
        return 0.0
    local = elapsed_s - start_s
    if local < max(rise_s, 1.0e-6):
        u = clamp(local / max(rise_s, 1.0e-6), 0.0, 1.0)
        return u * u * (3.0 - 2.0 * u)
    if local <= max(0.0, duration_s - fall_s):
        return 1.0
    if local <= duration_s:
        u = clamp((duration_s - local) / max(fall_s, 1.0e-6), 0.0, 1.0)
        return u * u * (3.0 - 2.0 * u)
    return 0.0



def minimum_jerk_step(u: float) -> float:
    """Quintic 0→1 transition with zero velocity/acceleration at both ends."""
    u = clamp(float(u), 0.0, 1.0)
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


def minimum_jerk_envelope(
    elapsed_s: float,
    start_s: float,
    duration_s: float,
    rise_s: float,
    fall_s: float,
) -> float:
    """C2-continuous rise/hold/fall envelope for RL-like smooth commands."""
    if elapsed_s < start_s or duration_s <= 0.0:
        return 0.0
    local = elapsed_s - start_s
    rise_s = max(float(rise_s), 1.0e-6)
    fall_s = max(float(fall_s), 1.0e-6)
    if local < rise_s:
        return minimum_jerk_step(local / rise_s)
    if local <= max(0.0, duration_s - fall_s):
        return 1.0
    if local <= duration_s:
        return minimum_jerk_step((duration_s - local) / fall_s)
    return 0.0

def _stable_uniform(seed: int, index: int, stream: int = 0) -> float:
    payload = f"{int(seed)}:{int(index)}:{int(stream)}".encode("utf-8")
    digest = hashlib.blake2s(payload, digest_size=8).digest()
    integer = int.from_bytes(digest, byteorder="little", signed=False)
    return integer / float((1 << 64) - 1)


def _profile_window(profile: dict[str, Any], elapsed_s: float) -> tuple[float, float, float]:
    start = float(profile.get("start_seconds", 0.0))
    duration = float(profile.get("duration_seconds", 0.0))
    if duration <= 0.0:
        duration = max(0.0, float(profile.get("end_seconds", start)) - start)
    envelope = smooth_step_gain(
        elapsed_s,
        start,
        duration,
        float(profile.get("rise_seconds", 0.25)),
        float(profile.get("fall_seconds", 0.25)),
    )
    return envelope, max(0.0, elapsed_s - start), duration


def command_profile_gain(profile: dict[str, Any] | None, elapsed_s: float) -> float:
    """Evaluate a deterministic profile used for commands and disturbances.

    Supported types: constant, trapezoid, s_curve, minimum_jerk, piecewise,
    sine/single_tone, triangle, chirp/linear_chirp, multisine,
    band_limited_random, prbs and random_hold. All stochastic-looking profiles are fully
    deterministic for a given seed and time, so train/validation/holdout remain
    reproducible.
    """
    if not profile:
        return 1.0

    profile_type = str(profile.get("type", "constant")).lower()
    amplitude = float(profile.get("amplitude", profile.get("gain", 1.0)))
    offset = float(profile.get("offset", 0.0))

    if profile_type == "constant":
        if "duration_seconds" not in profile and "end_seconds" not in profile:
            return offset + amplitude
        envelope, _local, _duration = _profile_window(profile, elapsed_s)
        return offset + envelope * amplitude

    if profile_type == "trapezoid":
        envelope, _local, _duration = _profile_window(profile, elapsed_s)
        return offset + envelope * amplitude

    if profile_type in {"s_curve", "minimum_jerk"}:
        start = float(profile.get("start_seconds", 0.0))
        duration = float(profile.get("duration_seconds", 0.0))
        if duration <= 0.0:
            duration = max(0.0, float(profile.get("end_seconds", start)) - start)
        envelope = minimum_jerk_envelope(
            elapsed_s,
            start,
            duration,
            float(profile.get("rise_seconds", 0.45)),
            float(profile.get("fall_seconds", 0.55)),
        )
        return offset + envelope * amplitude

    if profile_type == "piecewise":
        total = offset
        for segment in profile.get("segments", []):
            total += command_profile_gain(segment, elapsed_s)
        return total

    envelope, local, duration = _profile_window(profile, elapsed_s)
    if envelope <= 0.0:
        return offset

    if profile_type in {"sine", "single_tone"}:
        value = math.sin(
            2.0 * math.pi * float(profile.get("frequency_hz", 1.0)) * local
            + float(profile.get("phase_rad", 0.0))
        )
        return offset + envelope * amplitude * value

    if profile_type == "triangle":
        frequency = max(1.0e-6, float(profile.get("frequency_hz", 0.25)))
        phase_cycles = float(profile.get("phase_rad", 0.0)) / (2.0 * math.pi)
        cycle = (frequency * local + phase_cycles) % 1.0
        value = 4.0 * abs(cycle - 0.5) - 1.0
        return offset + envelope * amplitude * value

    if profile_type in {"chirp", "linear_chirp"}:
        f0 = float(profile.get("start_frequency_hz", 0.05))
        f1 = float(profile.get("end_frequency_hz", 1.0))
        sweep_duration = max(duration, 1.0e-6)
        rate = (f1 - f0) / sweep_duration
        phase = 2.0 * math.pi * (f0 * local + 0.5 * rate * local * local)
        phase += float(profile.get("phase_rad", 0.0))
        return offset + envelope * amplitude * math.sin(phase)

    if profile_type in {"multisine", "band_limited_random"}:
        components = profile.get("components", [])
        value = 0.0
        amplitude_sum = 0.0
        for component in components:
            component_amplitude = float(component.get("amplitude", 1.0))
            value += component_amplitude * math.sin(
                2.0 * math.pi
                * float(component.get("frequency_hz", 0.1))
                * local
                + float(component.get("phase_rad", 0.0))
            )
            amplitude_sum += abs(component_amplitude)
        if bool(profile.get("normalize", True)) and amplitude_sum > 1.0:
            value /= amplitude_sum
        return offset + envelope * amplitude * value

    if profile_type in {"prbs", "random_hold"}:
        hold_s = max(1.0e-3, float(profile.get("hold_seconds", 0.4)))
        index = int(math.floor(local / hold_s))
        seed = int(profile.get("seed", 0))
        uniform = _stable_uniform(seed, index, int(profile.get("stream", 0)))
        if profile_type == "prbs":
            value = 1.0 if uniform >= 0.5 else -1.0
        else:
            value = 2.0 * uniform - 1.0
        return offset + envelope * amplitude * value

    raise ValueError(f"Unsupported profile type: {profile_type}")


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def mixed_xy_velocity_z_position_targets(
    velocity_north_m_s: float,
    velocity_east_m_s: float,
    target_down_m: float,
) -> tuple[list[float], list[float]]:
    """Build PX4 per-axis targets: xy velocity and absolute NED-z position."""
    if not finite((velocity_north_m_s, velocity_east_m_s, target_down_m)):
        raise ValueError("Mixed-axis trajectory targets must be finite")
    nan = float("nan")
    return (
        [nan, nan, float(target_down_m)],
        [float(velocity_north_m_s), float(velocity_east_m_s), nan],
    )
