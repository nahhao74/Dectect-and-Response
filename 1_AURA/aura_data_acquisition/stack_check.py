from __future__ import annotations

import argparse
import sys
import time

import rclpy
from px4_msgs.msg import VehicleStatus
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from .collector_common import absolute_topic, normalize_namespace


REQUIRED_RELATIVE_TOPICS = (
    "fmu/out/vehicle_status",
    "fmu/out/sensor_combined",
    "fmu/out/vehicle_local_position",
    "fmu/out/vehicle_local_position_setpoint",
    "fmu/out/vehicle_attitude",
    "fmu/out/vehicle_attitude_setpoint",
    "fmu/out/control_allocator_status",
    "fmu/out/actuator_motors",
    "fmu/out/vehicle_thrust_setpoint",
    "fmu/out/vehicle_torque_setpoint",
    "fmu/out/battery_status",
)


def find_topic(names: list[str], expected: str) -> str | None:
    if expected in names:
        return expected
    candidates = [name for name in names if name.startswith(expected + "_v")]
    return candidates[0] if candidates else None


def vehicle_ready(status: VehicleStatus | None) -> bool:
    return bool(
        status is not None
        and status.pre_flight_checks_pass
        and not status.failsafe
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--namespaces", nargs="+", default=["uav_a", "uav_b"])
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=[sys.argv[0], *ros_args])
    node = Node("aura_data_acquisition_stack_check")
    statuses: dict[str, VehicleStatus] = {}
    _subscriptions = [
        node.create_subscription(
            VehicleStatus,
            absolute_topic(normalize_namespace(namespace), "fmu/out/vehicle_status"),
            lambda message, namespace=namespace: statuses.__setitem__(namespace, message),
            qos_profile_sensor_data,
        )
        for namespace in args.namespaces
    ]
    deadline = time.monotonic() + args.timeout
    last_missing: list[str] = []
    last_unhealthy: list[str] = list(args.namespaces)

    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        names = sorted(name for name, _types in node.get_topic_names_and_types())
        root_topics = [name for name in names if name.startswith("/fmu/")]
        if root_topics:
            print("Invalid root PX4 topics detected:")
            for name in root_topics:
                print(f"  {name}")
            node.destroy_node()
            rclpy.shutdown()
            raise SystemExit(3)

        missing = []
        resolved = []
        for namespace in args.namespaces:
            ns = normalize_namespace(namespace)
            for rel in REQUIRED_RELATIVE_TOPICS:
                expected = absolute_topic(ns, rel)
                actual = find_topic(names, expected)
                if actual is None:
                    missing.append(expected)
                else:
                    resolved.append(actual)
        unhealthy = [
            namespace
            for namespace in args.namespaces
            if not vehicle_ready(statuses.get(namespace))
        ]
        if not missing and not unhealthy:
            print("AURA_STACK_TOPICS_VALID: True")
            print("AURA_STACK_PREFLIGHT_VALID: True")
            for name in resolved:
                print(name)
            node.destroy_node()
            rclpy.shutdown()
            return
        last_missing = missing
        last_unhealthy = unhealthy

    print("Timed out waiting for stack readiness:")
    for name in last_missing:
        print(f"  missing topic: {name}")
    for namespace in last_unhealthy:
        print(f"  preflight not ready: {namespace}")
    print(
        "Leave the stack running and execute: "
        "ros2 run aura_data_acquisition diagnose_imu.sh"
    )
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(2)


if __name__ == "__main__":
    main()
