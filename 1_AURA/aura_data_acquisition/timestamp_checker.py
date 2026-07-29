from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass

import rclpy
from px4_msgs.msg import SensorCombined
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)

from .collector_common import absolute_topic, normalize_namespace


PX4_SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=50,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


@dataclass
class TimestampStats:
    count: int = 0
    zero: int = 0
    duplicate: int = 0
    backward: int = 0
    non_increasing: int = 0
    boot: int = 0
    epoch: int = 0
    domain_switches: int = 0
    first_domain: str | None = None
    last_domain: str | None = None
    first: int | None = None
    last: int | None = None

    def update(self, timestamp: int) -> None:
        value = int(timestamp)
        self.count += 1

        if value == 0:
            self.zero += 1

        domain = "epoch" if value >= 1_000_000_000_000 else "boot"
        if domain == "epoch":
            self.epoch += 1
        else:
            self.boot += 1
        if self.first_domain is None:
            self.first_domain = domain
        if self.last_domain is not None and domain != self.last_domain:
            self.domain_switches += 1
        self.last_domain = domain

        if self.first is None:
            self.first = value

        if self.last is not None:
            if value == self.last:
                self.duplicate += 1
            if value < self.last:
                self.backward += 1
            if value <= self.last:
                self.non_increasing += 1

        self.last = value


class Checker(Node):
    def __init__(self, topic: str) -> None:
        super().__init__("aura_data_acquisition_timestamp_checker")
        self.stats = TimestampStats()
        self.topic = topic
        self.subscription = self.create_subscription(
            SensorCombined,
            topic,
            self._callback,
            PX4_SENSOR_QOS,
        )

    def _callback(self, message: SensorCombined) -> None:
        self.stats.update(message.timestamp)

    def reset_stats(self) -> None:
        self.stats = TimestampStats()


def discover_sensor_topic(
    node: Node,
    namespace: str,
    explicit_topic: str | None,
    timeout_s: float,
) -> str:
    if explicit_topic:
        return explicit_topic

    base = absolute_topic(namespace, "fmu/out/sensor_combined")
    deadline = time.monotonic() + max(timeout_s, 0.0)

    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        names = sorted(name for name, _types in node.get_topic_names_and_types())

        if base in names:
            return base

        versioned = [name for name in names if name.startswith(base + "_v")]
        if versioned:
            return versioned[0]

    # Return the expected topic so the subscriber can still wait for late DDS
    # discovery instead of failing only because startup was slow.
    return base


def wait_for_first_sample(
    node: Checker,
    timeout_s: float,
    retries: int,
    retry_delay_s: float,
) -> tuple[bool, float, int]:
    """Wait for PX4 to publish the first SensorCombined sample.

    Topic discovery may complete before Gazebo has initialized its clock and
    sensors. This separate startup gate prevents a false samples=0 failure.
    """
    total_started = time.monotonic()
    attempts = max(1, retries)

    for attempt in range(1, attempts + 1):
        attempt_started = time.monotonic()
        deadline = attempt_started + max(timeout_s, 0.0)

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.stats.count > 0:
                return True, time.monotonic() - total_started, attempt

        if attempt < attempts:
            publisher_count = node.count_publishers(node.topic)
            print(
                "PX4 sensor startup wait "
                f"topic={node.topic} attempt={attempt}/{attempts} "
                f"publisher_count={publisher_count} samples=0; retrying..."
            )

            retry_deadline = time.monotonic() + max(retry_delay_s, 0.0)
            while rclpy.ok() and time.monotonic() < retry_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.stats.count > 0:
                    return True, time.monotonic() - total_started, attempt

    return False, time.monotonic() - total_started, attempts


def measure_timestamps(node: Checker, duration_s: float) -> float:
    """Collect a clean timestamp measurement window after startup is ready."""
    node.reset_stats()
    started = time.monotonic()
    deadline = started + max(duration_s, 0.0)

    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    return max(time.monotonic() - started, 1e-9)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Validate PX4 SensorCombined timestamp monotonicity."
    )
    parser.add_argument("--namespace", default="uav_a")
    parser.add_argument("--topic", default=None)
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--min-samples", type=int, default=100)
    parser.add_argument(
        "--expected-domain",
        choices=("auto", "boot", "epoch"),
        default="auto",
        help="Require one PX4 timestamp domain during the measurement window.",
    )
    parser.add_argument(
        "--max-publishers",
        type=int,
        default=1,
        help="Reject the stream when more publishers than this are discovered.",
    )
    parser.add_argument("--discovery-timeout", type=float, default=15.0)
    parser.add_argument(
        "--startup-timeout",
        type=float,
        default=30.0,
        help="Maximum seconds to wait for the first sample per attempt.",
    )
    parser.add_argument(
        "--retries",
        type=int,
        default=3,
        help="Number of first-sample startup attempts.",
    )
    parser.add_argument(
        "--retry-delay",
        type=float,
        default=2.0,
        help="Seconds between startup attempts.",
    )
    args, ros_args = parser.parse_known_args()

    node: Checker | None = None
    discovery_node: Node | None = None

    try:
        rclpy.init(args=[sys.argv[0], *ros_args])

        namespace = normalize_namespace(args.namespace)
        discovery_node = Node("aura_data_acquisition_topic_discovery")
        topic = discover_sensor_topic(
            discovery_node,
            namespace,
            args.topic,
            args.discovery_timeout,
        )
        discovery_node.destroy_node()
        discovery_node = None

        node = Checker(topic)
        ready, startup_elapsed, attempts_used = wait_for_first_sample(
            node,
            timeout_s=args.startup_timeout,
            retries=args.retries,
            retry_delay_s=args.retry_delay,
        )

        if not ready:
            publisher_count = node.count_publishers(topic)
            print(
                "PX4 sensor timestamp check failed before measurement: "
                f"namespace={namespace} topic={topic} "
                f"startup_wait_s={startup_elapsed:.3f} "
                f"attempts={attempts_used} "
                f"publisher_count={publisher_count} samples=0."
            )
            print(
                "PX4 did not publish SensorCombined before the startup timeout. "
                "Run diagnose_imu.sh and inspect PX4/Gazebo/MicroXRCEAgent logs."
            )
            code = 2
        else:
            print(
                "PX4 sensor stream ready "
                f"namespace={namespace} topic={topic} "
                f"startup_wait_s={startup_elapsed:.3f} "
                f"attempt={attempts_used}"
            )

            elapsed = measure_timestamps(node, args.duration)
            stats = node.stats
            rate = stats.count / elapsed

            publisher_count = node.count_publishers(topic)
            print(
                "PX4 sensor timestamp check "
                f"namespace={namespace} topic={topic} duration_s={elapsed:.3f} "
                f"samples={stats.count} rate_hz={rate:.3f} "
                f"publisher_count={publisher_count} "
                f"zero={stats.zero} duplicate={stats.duplicate} "
                f"backward={stats.backward} "
                f"non_increasing={stats.non_increasing} "
                f"boot={stats.boot} epoch={stats.epoch} "
                f"domain_switches={stats.domain_switches}"
            )

            domain_valid = stats.domain_switches == 0
            if args.expected_domain == "boot":
                domain_valid = domain_valid and stats.boot == stats.count
            elif args.expected_domain == "epoch":
                domain_valid = domain_valid and stats.epoch == stats.count

            valid = (
                stats.count >= max(args.min_samples, 1)
                and stats.zero == 0
                and stats.non_increasing == 0
                and domain_valid
                and publisher_count <= max(args.max_publishers, 1)
            )

            if valid:
                print("PX4_SENSOR_TIMESTAMP_VALID: True")
                code = 0
            else:
                print(
                    "PX4 sensor timestamp check failed: sample count, "
                    "monotonicity, timestamp-domain, or publisher-count gate "
                    "did not pass."
                )
                code = 2

        raise SystemExit(code)

    finally:
        if discovery_node is not None:
            discovery_node.destroy_node()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
