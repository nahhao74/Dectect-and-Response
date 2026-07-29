import time
from pathlib import Path

from aura_data_acquisition.quality_monitor import OnlineQualityMonitor, StreamStats


def thresholds():
    return {
        "online": {
            "first_data_timeout_seconds": 180.0,
            "warmup_seconds_after_first_row": 20.0,
            "file_stall_timeout_seconds": 120.0,
            "control_min_hz": 45.0,
            "imu_min_hz": 180.0,
            "control_max_gap_ms": 100.0,
            "imu_max_gap_ms": 25.0,
            "timestamp_reverse_count_max": 0,
            "nonfinite_fraction_max": 0.0,
            "actuator_fresh_fraction_min": 0.97,
            "hard_saturation_fraction_max": 0.01,
        }
    }


def test_missing_imu_is_rejected_after_warmup(tmp_path: Path):
    stage = tmp_path / "stage"
    campaign = tmp_path / "campaign"
    stage.mkdir(); campaign.mkdir()
    monitor = OnlineQualityMonitor(stage, "train", thresholds(), campaign)
    state = monitor.vehicles["A"]
    now = time.monotonic()
    state.first_data_wall = now - 30.0
    state.control.last_row_wall = now
    state.control.current_scenario = "S0"
    state.control.timestamps_us.extend([0, 20_000, 40_000])
    assert "no_imu_data" in monitor._vehicle_reasons("A")


def test_duplicate_timestamp_is_not_reverse_and_not_rate_sample():
    stats = StreamStats()
    stats.add_timestamp(1_000_000)
    stats.add_timestamp(1_020_000)
    stats.add_timestamp(1_020_000)
    stats.add_timestamp(1_040_000)
    assert stats.reverse == 0
    assert stats.duplicate == 1
    assert list(stats.timestamps_us) == [1_000_000, 1_020_000, 1_040_000]
    assert abs(stats.rate_hz() - 50.0) < 1e-9


def test_strictly_decreasing_timestamp_is_reverse():
    stats = StreamStats()
    stats.add_timestamp(1_000_000)
    stats.add_timestamp(1_020_000)
    stats.add_timestamp(1_010_000)
    assert stats.reverse == 1
    assert list(stats.timestamps_us) == [1_000_000, 1_020_000]


def test_hover_command_change_age_is_diagnostic_not_failure(tmp_path: Path):
    stage = tmp_path / "stage"
    campaign = tmp_path / "campaign"
    stage.mkdir(); campaign.mkdir()
    monitor = OnlineQualityMonitor(stage, "train", thresholds(), campaign)
    state = monitor.vehicles["A"]
    now = time.monotonic()
    state.first_data_wall = now - 30.0
    state.control.last_row_wall = now
    state.imu.last_row_wall = now
    state.control.current_scenario = "HOVER"
    state.imu.current_scenario = "HOVER"
    state.control.timestamps_us.extend([0, 20_000, 40_000])
    state.imu.timestamps_us.extend([0, 4_000, 8_000])
    state.control.command_ages_s.extend([6.5, 7.0, 7.5])
    state.control.actuator_fresh.extend([1, 1, 1])
    state.control.hard_saturation.extend([0, 0, 0])
    assert all(not reason.startswith("command_age") for reason in monitor._vehicle_reasons("A"))


def test_scenario_reset_clears_quality_counters():
    stats = StreamStats()
    stats.current_scenario = "S0"
    stats.nonfinite = 2
    stats.total = 10
    stats.reverse = 1
    stats.duplicate = 3
    stats.timestamps_us.extend([1, 2, 3])
    stats.reset_window("S1")
    assert stats.current_scenario == "S1"
    assert stats.nonfinite == 0
    assert stats.total == 0
    assert stats.reverse == 0
    assert stats.duplicate == 0
    assert not stats.timestamps_us
