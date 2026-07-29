from __future__ import annotations

import argparse
import hashlib
import os
import re
import shutil
import sys
from pathlib import Path


WORLD_RE = re.compile(r'(<world\s+name\s*=\s*["\'])([^"\']+)(["\'])', re.I)


def replace_world_name(text: str, new_name: str) -> str:
    replaced, count = WORLD_RE.subn(
        lambda match: f"{match.group(1)}{new_name}{match.group(3)}",
        text,
        count=1,
    )
    if count != 1:
        raise RuntimeError("Could not find exactly one opening <world name=...> tag")
    return replaced


def normalize_world(text: str) -> bytes:
    normalized = replace_world_name(text, "AURA_COMMON")
    return normalized.replace("\r\n", "\n").encode("utf-8")


def paths(px4_dir: Path) -> tuple[Path, Path, Path, Path]:
    world_dir = px4_dir / "Tools" / "simulation" / "gz" / "worlds"
    source = world_dir / "default.sdf"
    world_a = world_dir / "sim_world_a.sdf"
    world_b = world_dir / "sim_world_b.sdf"
    server_config = (
        px4_dir
        / "src"
        / "modules"
        / "simulation"
        / "gz_bridge"
        / "server.config"
    )
    # PX4 main/newer trees may keep the Gazebo server systems in
    # gz_bridge/server.config.  PX4 release/1.15 declares the same systems
    # directly in the world SDF and has no server.config.
    plugin_config = server_config if server_config.is_file() else source
    return source, world_a, world_b, plugin_config


def verify_plugin_config(plugin_config: Path) -> None:
    if not plugin_config.is_file():
        raise FileNotFoundError(
            f"Missing PX4 Gazebo plugin configuration: {plugin_config}"
        )
    content = plugin_config.read_text(encoding="utf-8", errors="replace")
    required = {
        "IMU": "gz-sim-imu-system",
        "wrench": "gz-sim-apply-link-wrench-system",
        "physics": "gz-sim-physics-system",
        "air pressure": "gz-sim-air-pressure-system",
    }
    # Newer PX4 server.config layouts source magnetometer data from Gazebo.
    # release/1.15 instead runs PX4's sensor_mag_sim module, so its world SDF
    # intentionally has no Gazebo magnetometer system.
    if plugin_config.name == "server.config":
        required["magnetometer"] = "gz-sim-magnetometer-system"
    missing = [label for label, token in required.items() if token not in content]
    if missing:
        raise RuntimeError(
            f"PX4 Gazebo plugin configuration {plugin_config} is missing "
            "required systems: " + ", ".join(missing)
        )


def prepare(px4_dir: Path, force: bool = True) -> tuple[Path, Path]:
    source, world_a, world_b, plugin_config = paths(px4_dir)
    if not source.is_file():
        raise FileNotFoundError(f"PX4 default world not found: {source}")
    verify_plugin_config(plugin_config)

    source_text = source.read_text(encoding="utf-8")
    for target, name in ((world_a, "sim_world_a"), (world_b, "sim_world_b")):
        generated = replace_world_name(source_text, name)
        if force or not target.exists() or target.read_text(encoding="utf-8") != generated:
            target.write_text(generated, encoding="utf-8")
    return world_a, world_b


def check(px4_dir: Path) -> int:
    source, world_a, world_b, plugin_config = paths(px4_dir)
    verify_plugin_config(plugin_config)
    if not world_a.is_file() or not world_b.is_file():
        print("World files are missing. Run: ros2 run aura_data_acquisition prepare_worlds")
        return 2

    text_a = world_a.read_text(encoding="utf-8")
    text_b = world_b.read_text(encoding="utf-8")
    normalized_a = normalize_world(text_a)
    normalized_b = normalize_world(text_b)
    digest_a = hashlib.sha256(normalized_a).hexdigest()
    digest_b = hashlib.sha256(normalized_b).hexdigest()

    print(f"world_a={world_a}")
    print(f"world_b={world_b}")
    print(f"normalized_sha256_a={digest_a}")
    print(f"normalized_sha256_b={digest_b}")
    valid = normalized_a == normalized_b
    print(f"WORLD_EQUIVALENCE_VALID: {valid}")
    if "sim_world_a" not in text_a or "sim_world_b" not in text_b:
        print("World name check failed.")
        return 3
    return 0 if valid else 4


def main_prepare() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--px4-dir",
        default=os.environ.get("PX4_DIR", str(Path.home() / "PX4-Autopilot")),
    )
    args = parser.parse_args()
    world_a, world_b = prepare(Path(args.px4_dir).expanduser().resolve())
    print(f"Prepared {world_a}")
    print(f"Prepared {world_b}")
    sys.exit(check(Path(args.px4_dir).expanduser().resolve()))


def main_check() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--px4-dir",
        default=os.environ.get("PX4_DIR", str(Path.home() / "PX4-Autopilot")),
    )
    args = parser.parse_args()
    sys.exit(check(Path(args.px4_dir).expanduser().resolve()))


if __name__ == "__main__":
    main_check()
