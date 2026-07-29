from pathlib import Path
from types import SimpleNamespace

from aura.hover_runtime import (
    HoverRuntimeConfig,
    HoverTwoRateDetector,
    load_hover_runtime_config,
)
from aura.runtime_node import _sensor_timestamp_us


def _config() -> HoverRuntimeConfig:
    return HoverRuntimeConfig(
        fast_threshold=4.0,
        persistent_decay=0.95,
        persistent_kappa=0.5,
        persistent_clip=3.0,
        persistent_threshold=2.0,
        clear_dwell_s=0.05,
        imu_mean=(0.0, 0.0),
        imu_cholesky=((1.0, 0.0), (0.0, 1.0)),
        persistent_mean=(0.0, 0.0),
        persistent_cholesky=((1.0, 0.0), (0.0, 1.0)),
        warmup_s=0.02,
    )


def test_incremental_two_rate_detector_fast_entry_persistent_hold_and_clear():
    detector = HoverTwoRateDetector(_config())
    detector.update_effort(0.00, (0.0, 0.0))
    detector.update_effort(0.01, (0.0, 0.0))
    detector.update_effort(0.02, (0.0, 0.0))
    detector.update_imu(0.020, (0.0, 0.0))

    triggered = detector.update_imu(0.024, (3.0, 0.0))
    detector.update_effort(0.03, (3.0, 0.0))
    detector.update_effort(0.04, (3.0, 0.0))
    held = detector.update_imu(0.080, (3.0, 0.0))

    detector.update_effort(0.09, (0.0, 0.0))
    detector.update_effort(0.10, (0.0, 0.0))
    detector.update_effort(0.11, (0.0, 0.0))
    cleared = detector.update_imu(0.140, (3.0, 0.0))

    assert triggered.wind_active and triggered.confidence == 1.0
    assert not triggered.persistent_active
    assert held.wind_active and held.persistent_active
    assert not cleared.wind_active


def test_runtime_loads_only_artifacts_that_pass(tmp_path: Path):
    source = Path(__file__).resolve().parents[1] / "artifacts/current"
    config = load_hover_runtime_config(source)

    assert config.fast_threshold > 0.0
    assert config.persistent_threshold > 0.0
    assert _sensor_timestamp_us(SimpleNamespace(timestamp=123)) == 123
    assert _sensor_timestamp_us(
        SimpleNamespace(timestamp=123, timestamp_sample=456)
    ) == 456
