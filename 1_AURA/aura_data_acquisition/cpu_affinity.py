from __future__ import annotations

import json
import os
import threading
import time
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Iterable

from .common import write_json


def _online_cpus() -> list[int]:
    try:
        return sorted(os.sched_getaffinity(0))
    except AttributeError:
        return list(range(os.cpu_count() or 1))


def _core_key(cpu: int) -> tuple[int, int]:
    base = Path(f"/sys/devices/system/cpu/cpu{cpu}/topology")
    try:
        package = int((base / "physical_package_id").read_text().strip())
        core = int((base / "core_id").read_text().strip())
        return package, core
    except OSError:
        return 0, cpu


def _max_frequency(cpu: int) -> int:
    for name in ("cpuinfo_max_freq", "scaling_max_freq"):
        path = Path(f"/sys/devices/system/cpu/cpu{cpu}/cpufreq/{name}")
        try:
            return int(path.read_text().strip())
        except (OSError, ValueError):
            pass
    return 0


def _format_cpus(cpus: Iterable[int]) -> str:
    return ",".join(str(v) for v in sorted(set(cpus)))


@dataclass
class AffinityPlan:
    reserved: list[int]
    service: list[int]
    px4_a: list[int]
    px4_b: list[int]
    collector_a: list[int]
    collector_b: list[int]
    gazebo_a: list[int]
    gazebo_b: list[int]
    workload_all: list[int]

    def as_dict(self) -> dict:
        return asdict(self)


def build_plan() -> AffinityPlan:
    groups: dict[tuple[int, int], list[int]] = {}
    for cpu in _online_cpus():
        groups.setdefault(_core_key(cpu), []).append(cpu)
    physical = list(groups.values())
    physical.sort(key=lambda group: (_max_frequency(group[0]), -group[0]), reverse=True)
    if len(physical) == 1:
        only = physical[0]
        return AffinityPlan(only, only, only, only, only, only, only, only, only)
    reserved_group = physical[-1]
    work = physical[:-1]
    while len(work) < 6:
        work.append(work[len(work) % len(work)])
    px4_a_g, px4_b_g = work[0], work[1]
    collector_a_g, collector_b_g = work[2], work[3]
    service_group = work[-1]
    remaining = work[4:-1] if len(work) > 6 else work[4:]
    remaining = remaining or work[2:4]
    gaz_a_groups = remaining[::2] or [px4_a_g]
    gaz_b_groups = remaining[1::2] or [px4_b_g]
    flatten = lambda gs: sorted({cpu for group in gs for cpu in group})
    service_groups = [service_group]
    all_work = flatten(work)
    return AffinityPlan(
        reserved=flatten([reserved_group]),
        service=flatten(service_groups),
        px4_a=sorted(px4_a_g),
        px4_b=sorted(px4_b_g),
        collector_a=sorted(collector_a_g),
        collector_b=sorted(collector_b_g),
        gazebo_a=flatten(gaz_a_groups),
        gazebo_b=flatten(gaz_b_groups),
        workload_all=all_work,
    )


def _read_pid(path: Path) -> int | None:
    try:
        value = int(path.read_text().strip())
        os.kill(value, 0)
        return value
    except (OSError, ValueError):
        return None


def _process_table() -> tuple[dict[int, int], dict[int, str]]:
    parents: dict[int, int] = {}
    commands: dict[int, str] = {}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        try:
            stat = (entry / "stat").read_text(errors="replace")
            right = stat.rfind(")")
            fields = stat[right + 2 :].split()
            parents[pid] = int(fields[1])
            commands[pid] = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
        except (OSError, ValueError, IndexError):
            continue
    return parents, commands


def _descendants(root: int, parents: dict[int, int]) -> set[int]:
    result = {root}
    changed = True
    while changed:
        changed = False
        for pid, parent in parents.items():
            if parent in result and pid not in result:
                result.add(pid)
                changed = True
    return result


class AffinitySupervisor(threading.Thread):
    def __init__(self, base_runtime_root: Path, runtime_root: Path, interval_s: float = 2.0) -> None:
        super().__init__(daemon=True)
        self.base_runtime_root = base_runtime_root
        self.runtime_root = runtime_root
        self.interval_s = interval_s
        self.plan = build_plan()
        self.stop_event = threading.Event()
        self.applied_count = 0
        self.failures: list[str] = []
        self.expanded = False
        write_json(runtime_root / "cpu_affinity_plan.json", self.plan.as_dict())

    def stop(self) -> None:
        self.stop_event.set()

    def expand_heavy_pools(self) -> None:
        self.expanded = True

    def _set(self, pid: int, cpus: list[int]) -> None:
        if not cpus:
            return
        try:
            os.sched_setaffinity(pid, set(cpus))
            self.applied_count += 1
        except (OSError, ProcessLookupError) as exc:
            if len(self.failures) < 20:
                self.failures.append(f"pid={pid}:{exc}")

    def apply_once(self) -> None:
        parents, commands = _process_table()
        roots = {
            "agent": _read_pid(self.base_runtime_root / "shared/agent.pid"),
            "px4_a": _read_pid(self.base_runtime_root / "A/px4_group.pid"),
            "px4_b": _read_pid(self.base_runtime_root / "B/px4_group.pid"),
            "bridge_a": _read_pid(self.base_runtime_root / "A/wrench_bridge_group.pid"),
            "bridge_b": _read_pid(self.base_runtime_root / "B/wrench_bridge_group.pid"),
            "collector_a": _read_pid(self.base_runtime_root / "A/collector_group.pid"),
            "collector_b": _read_pid(self.base_runtime_root / "B/collector_group.pid"),
        }
        for label, root in roots.items():
            if root is None:
                continue
            for pid in _descendants(root, parents):
                cmd = commands.get(pid, "").lower()
                if label == "agent" or "parameter_bridge" in cmd:
                    cpus = self.plan.service
                elif label == "collector_a":
                    cpus = self.plan.collector_a
                elif label == "collector_b":
                    cpus = self.plan.collector_b
                elif label == "px4_a":
                    if "/px4 " in cmd or cmd.endswith("/px4"):
                        cpus = self.plan.px4_a
                    else:
                        cpus = self.plan.workload_all if self.expanded else self.plan.gazebo_a
                elif label == "px4_b":
                    if "/px4 " in cmd or cmd.endswith("/px4"):
                        cpus = self.plan.px4_b
                    else:
                        cpus = self.plan.workload_all if self.expanded else self.plan.gazebo_b
                else:
                    cpus = self.plan.service
                self._set(pid, cpus)
        write_json(self.runtime_root / "cpu_affinity_status.json", {
            "plan": self.plan.as_dict(),
            "applied_count": self.applied_count,
            "failures": self.failures,
            "expanded": self.expanded,
        })

    def run(self) -> None:
        while not self.stop_event.is_set():
            self.apply_once()
            self.stop_event.wait(self.interval_s)
