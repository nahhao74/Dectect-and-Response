from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import subprocess
from pathlib import Path
from typing import Any

from .common import write_json

DEFAULT_STATE = Path("/tmp/aura_data_acquisition/system_profile_state.json")


def _run(command: list[str]) -> tuple[int, str]:
    result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
    return result.returncode, (result.stdout or "").strip()


def _read_governors() -> dict[str, str]:
    values: dict[str, str] = {}
    for path in sorted(Path("/sys/devices/system/cpu").glob("cpu[0-9]*/cpufreq/scaling_governor")):
        try:
            values[str(path)] = path.read_text(encoding="utf-8").strip()
        except OSError:
            pass
    return values


def _set_governor_direct(governor: str) -> bool:
    changed = False
    for path in sorted(Path("/sys/devices/system/cpu").glob("cpu[0-9]*/cpufreq/scaling_governor")):
        try:
            path.write_text(governor, encoding="utf-8")
            changed = True
        except OSError:
            pass
    return changed


class SystemProfileManager:
    """Switch to performance for collection and restore the exact previous state."""

    def __init__(self, state_path: Path = DEFAULT_STATE) -> None:
        self.state_path = state_path
        self.state: dict[str, Any] = {}
        self.active = False

    def snapshot(self) -> dict[str, Any]:
        profile = ""
        if shutil.which("powerprofilesctl"):
            code, output = _run(["powerprofilesctl", "get"])
            if code == 0:
                profile = output.splitlines()[-1].strip()
        return {
            "pid": os.getpid(),
            "power_profile": profile,
            "governors": _read_governors(),
        }

    def enable_performance(self) -> dict[str, Any]:
        self.state = self.snapshot()
        actions: list[str] = []
        success = False
        if shutil.which("powerprofilesctl"):
            code, output = _run(["powerprofilesctl", "set", "performance"])
            if code == 0:
                actions.append("powerprofilesctl:performance")
                success = True
            else:
                actions.append(f"powerprofilesctl_failed:{output[-200:]}")
        if not success and shutil.which("cpupower") and shutil.which("sudo"):
            code, output = _run(["sudo", "-n", "cpupower", "frequency-set", "-g", "performance"])
            if code == 0:
                actions.append("cpupower:performance")
                success = True
            else:
                actions.append(f"cpupower_failed:{output[-200:]}")
        if not success and _set_governor_direct("performance"):
            actions.append("sysfs_governor:performance")
            success = True
        self.state["actions"] = actions
        self.state["performance_enabled"] = success
        write_json(self.state_path, self.state)
        self.active = True
        return dict(self.state)

    def restore(self) -> dict[str, Any]:
        if not self.state and self.state_path.is_file():
            try:
                self.state = json.loads(self.state_path.read_text(encoding="utf-8"))
            except Exception:
                self.state = {}
        actions: list[str] = []
        previous = str(self.state.get("power_profile", "")).strip()
        if previous and shutil.which("powerprofilesctl"):
            code, output = _run(["powerprofilesctl", "set", previous])
            actions.append(f"powerprofilesctl_restore:{previous}:{code}")
        governors = self.state.get("governors", {})
        if isinstance(governors, dict):
            for path_text, value in governors.items():
                try:
                    Path(path_text).write_text(str(value), encoding="utf-8")
                except OSError:
                    continue
            if governors:
                actions.append("sysfs_governors_restored")
        self.active = False
        try:
            self.state_path.unlink()
        except FileNotFoundError:
            pass
        return {"restored": True, "actions": actions}

    def __enter__(self) -> "SystemProfileManager":
        self.enable_performance()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.restore()


def main_restore() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--state", default=str(DEFAULT_STATE))
    args = parser.parse_args()
    result = SystemProfileManager(Path(args.state)).restore()
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main_restore()
