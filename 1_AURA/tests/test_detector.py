import csv
import gzip
from dataclasses import replace

import numpy as np

import aura.tune_detector as detector

from aura.tune_detector import (
    DetectorConfig, DetectorSample, _auc, _evidence_diagnostics,
    _evaluate, _evaluate_alarm_sequences, _evaluate_candidates, _evaluate_modes,
    _confirmed_scores, _fast_branch_ablation,
    _imu_sequences,
    _nominal_cusum_threshold, _persistent_effort,
    _pre_event_nominal_samples, _rolling_prediction, _run_detector, _tune_mode,
    _two_rate_alarm_sequences, _two_rate_metrics, _with_causal_attitude,
)
from aura.interfaces import FlightModeXY


def _sample(index: int, value: tuple[float, float], active: bool, kind: str):
    return DetectorSample(
        index / 100.0, np.asarray(value), np.asarray(value), np.asarray(value),
        active, kind, "strong" if active else "calm", False,
        np.asarray(value), np.asarray(value), np.asarray(value),
        np.asarray(value), np.zeros(2), "A",
        np.asarray(value), np.asarray(value),
    )


def test_two_mode_baseline_tunes_without_suspect_state():
    nominal = [_sample(i, (0.0, 0.0), False, "calm") for i in range(100)]
    gust = [
        *[_sample(100 + i, (0.0, 0.0), False, "calm") for i in range(20)],
        *[_sample(120 + i, (5.0, -5.0), True, "wind_gust") for i in range(5)],
    ]

    config, metrics = _tune_mode([nominal, gust])

    assert config.mahalanobis_high_threshold >= config.mahalanobis_low_threshold
    assert metrics["pass"] is True
    assert metrics["missed_events"] == 0
    assert metrics["false_alarm_events"] == 0
    assert metrics["gust_latency_p95_ms"] == 0.0


def test_two_of_three_confirmation_requires_supporting_evidence():
    config = DetectorConfig(
        mahalanobis_low_threshold=4.0,
        mahalanobis_high_threshold=100.0,
        cusum_kappa=10.0,
        cusum_threshold=100.0,
        cusum_clip=3.0,
        acceleration_threshold=100.0,
        persistent_cusum_threshold=100.0,
        persistent_cusum_enabled=False,
        transition_scale=1.0,
        suspect_enabled=False,
    )
    one_spike = [_sample(0, (3.0, 0.0), False, "calm")]
    two_samples = [
        _sample(0, (3.0, 0.0), False, "calm"),
        _sample(1, (3.0, 0.0), False, "calm"),
    ]

    assert _run_detector(one_spike, config) == [False]
    corroborated = [
        replace(sample, acceleration=np.asarray((11.0, 0.0)))
        for sample in two_samples
    ]

    assert _run_detector(two_samples, config) == [False, False]
    assert _run_detector(corroborated, config) == [False, True]


def test_detector_calibration_excludes_post_event_recovery():
    sequence = [
        _sample(0, (0.0, 0.0), False, "calm"),
        _sample(1, (5.0, 0.0), True, "wind_gust"),
        _sample(2, (4.0, 0.0), False, "calm"),
    ]

    selected = _pre_event_nominal_samples([sequence])

    assert [sample.time_s for sample in selected] == [0.0]


def test_detector_report_identifies_false_alarm_scenario():
    config = DetectorConfig(
        4.0, 5.0, 10.0, 100.0, 3.0, 100.0, 100.0, False, 1.0, False,
    )
    sample = replace(
        _sample(0, (3.0, 0.0), False, "calm"),
        scenario_id="nominal_001",
    )

    metrics = _evaluate([[sample]], config)

    assert metrics["false_alarm_examples"] == [{
        "scenario_id": "nominal_001",
        "source_vehicle": "A",
        "time_s": 0.0,
        "reference_transition": False,
    }]


def test_event_metrics_count_one_disturbance_across_mode_segments():
    config = DetectorConfig(
        4.0, 5.0, 10.0, 100.0, 3.0, 100.0, 100.0, False, 1.0, False,
    )
    first = replace(
        _sample(0, (0.0, 0.0), True, "wind_steady"),
        scenario_id="wind_001",
    )
    second = replace(first, time_s=1.0)

    metrics = _evaluate([[first], [second]], config)

    assert metrics["events"] == 1


def test_event_metrics_count_one_disturbance_across_modes():
    config = DetectorConfig(
        4.0, 5.0, 10.0, 100.0, 3.0, 100.0, 100.0, False, 1.0, False,
    )
    hover = replace(
        _sample(0, (0.0, 0.0), True, "wind_steady"),
        scenario_id="wind_001",
    )
    moving = replace(hover, time_s=1.0)

    metrics = _evaluate_modes(
        {
            FlightModeXY.HOVER: [[hover]],
            FlightModeXY.MOVING: [[moving]],
        },
        {
            FlightModeXY.HOVER: config,
            FlightModeXY.MOVING: config,
        },
    )

    assert metrics["events"] == 1


def test_acceptance_uses_gust_median_from_raw_event_onset():
    delays = (0.01, 0.02, 0.5)
    alarm_sequences = []
    for index, delay in enumerate(delays):
        sample = replace(
            _sample(index, (0.0, 0.0), True, "wind_gust"),
            time_s=delay,
            scenario_id=f"gust_{index}",
            event_start_time_s=0.0,
        )
        alarm_sequences.append(([sample], [True]))

    metrics = _evaluate_alarm_sequences(alarm_sequences)

    assert metrics["gust_latency_median_ms"] == 20.0
    assert metrics["gust_latency_p95_ms"] > 20.0
    assert metrics["pass"] is True


def test_acceptance_allows_false_alarm_rate_at_six_per_hour():
    nominal = [
        replace(
            _sample(0, (0.0, 0.0), False, "calm"),
            time_s=0.0,
            scenario_id="nominal",
        ),
        replace(
            _sample(1, (0.0, 0.0), False, "calm"),
            time_s=600.0,
            scenario_id="nominal",
        ),
    ]
    alarm_sequences = [(nominal, [True, False])]
    for index in range(10):
        gust = replace(
            _sample(index, (0.0, 0.0), True, "wind_gust"),
            scenario_id=f"gust_{index}",
        )
        alarm_sequences.append(([gust], [True]))

    metrics = _evaluate_alarm_sequences(alarm_sequences)

    assert metrics["false_alarm_events"] == 1
    assert metrics["false_alarms_per_hour"] == 6.0
    assert metrics["pass"] is True


def test_acceleration_corroborates_but_command_transition_schedules_threshold():
    base = DetectorConfig(
        4.0, 100.0, 10.0, 100.0, 3.0, 4.0, 100.0, False, 1.0, False,
    )
    sample = _sample(0, (3.0, 0.0), False, "calm")

    assert _run_detector([sample, sample], base) == [False, True]
    assert _run_detector(
        [replace(sample, reference_transition=True)] * 2,
        replace(base, transition_scale=4.0),
    ) == [False, False]


def test_persistent_cusum_detects_evidence_without_one_step_spike():
    config = DetectorConfig(
        4.0, 100.0, 0.5, 100.0, 3.0, 100.0, 3.0, True, 1.0, False,
    )
    samples = [
        replace(
            _sample(i, (0.0, 0.0), False, "calm"),
            persistent_evidence=np.asarray((2.0, 0.0)),
        )
        for i in range(3)
    ]

    assert _run_detector(samples, config) == [False, False, True]


def test_fast_effort_change_triggers_immediately():
    config = DetectorConfig(
        4.0, 100.0, 10.0, 100.0, 3.0, 100.0, 100.0,
        True, 1.0, False, 4.0,
    )
    sample = replace(
        _sample(0, (0.0, 0.0), True, "wind_gust"),
        effort_change=np.asarray((3.0, 0.0)),
    )

    assert _run_detector([sample], config) == [True]
    assert _run_detector(
        [replace(sample, reference_transition=True)], config,
    ) == [False]


def test_fast_ablation_ignores_transition_spike():
    nominal = [
        replace(
            _sample(0, (0.0, 0.0), False, "calm"),
            scenario_id="nominal", time_s=0.0,
            effort_change=np.zeros(2),
        ),
        replace(
            _sample(1, (0.0, 0.0), False, "calm"),
            scenario_id="nominal", time_s=3600.0,
            effort_change=np.asarray((100.0, 0.0)),
            reference_transition=True,
        ),
    ]
    gust = [replace(
        _sample(0, (0.0, 0.0), True, "wind_gust"),
        scenario_id="gust", event_start_time_s=0.0,
        effort_change=np.asarray((3.0, 0.0)),
    )]

    point = _fast_branch_ablation(
        [nominal, gust], [nominal, gust], "effort_change",
        ignore_transitions=True,
    )["operating_points"]["1_per_hour"]

    assert point["threshold"] == 9.0
    assert point["validation"]["false_alarms_per_hour"] == 0.0
    assert point["validation"]["gust_recall_20ms"] == 1.0


def test_fast_ablation_accepts_existing_residual_rate_evidence():
    nominal = [replace(
        _sample(0, (0.0, 0.0), False, "calm"),
        scenario_id="nominal", residual_rate=np.zeros(2),
    )]
    gust = [replace(
        _sample(0, (0.0, 0.0), True, "wind_gust"),
        scenario_id="gust", event_start_time_s=0.0,
        residual_rate=np.asarray((3.0, 0.0)),
    )]

    point = _fast_branch_ablation(
        [nominal, gust], [nominal, gust], "residual_rate",
        ignore_transitions=True,
    )["operating_points"]["1_per_hour"]

    assert point["validation"]["gust_recall_20ms"] == 1.0


def test_two_of_three_confirmation_rejects_one_sample_spike():
    assert _confirmed_scores([100.0, 0.0, 0.0], (2, 3)) == [
        -float("inf"), 0.0, 0.0,
    ]
    assert _confirmed_scores([100.0, 90.0, 0.0], (2, 3)) == [
        -float("inf"), 90.0, 90.0,
    ]


def test_imu_sequence_uses_latest_past_control_label(tmp_path):
    control_path = tmp_path / "control.csv.gz"
    imu_path = tmp_path / "imu.csv.gz"
    control_rows = [
        {
            "flight_id": "f", "scenario_id": "s", "record_time_s": time_s,
            "aura_stage": "validation", "aura_mode": "HOVER",
            "aura_wind_active_label": active, "disturbance_class": "wind_gust",
            "aura_wind_level": "strong" if active == "1" else "calm",
            "reference_transition_active": "0", "source_vehicle": "A",
            "aura_usable": "1",
        }
        for time_s, active in (("0.000", "0"), ("0.010", "1"))
    ]
    with gzip.open(control_path, "wt", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=control_rows[0])
        writer.writeheader()
        writer.writerows(control_rows)
    imu_rows = [
        {
            "flight_id": "f", "scenario_id": "s", "record_time_s": time_s,
            "aura_stage": "validation", "aura_mode": "HOVER",
            "accel_x_m_s2": value, "accel_y_m_s2": "0",
        }
        for time_s, value in (("0.009", "1"), ("0.011", "3"))
    ]
    with gzip.open(imu_path, "wt", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=imu_rows[0])
        writer.writeheader()
        writer.writerows(imu_rows)

    sequence = _imu_sequences(
        imu_path, control_path, FlightModeXY.HOVER,
    )[0]

    assert [sample.wind_active for sample in sequence] == [False, True]
    assert sequence[1].event_start_time_s == 0.01
    assert np.allclose(sequence[1].imu_acceleration_change, (2.0, 0.0))


def test_two_rate_replay_reports_label_boundary_alarm_separately():
    sequence = [
        detector.FastSample(
            time_s, np.zeros(2),
            np.asarray((3.0, 0.0)) if time_s == 0.004 else np.zeros(2),
            time_s >= 0.008, "wind_gust", "strong", False,
            "A", "gust", 0.008,
        )
        for time_s in (0.0, 0.004, 0.008, 0.012, 0.016)
    ]

    alarms = _two_rate_alarm_sequences(
        [], [sequence], fast_threshold=4.0,
        persistent_threshold=100.0, clear_dwell_s=0.1,
    )
    metrics = _two_rate_metrics(alarms, detector.DEFAULT_ACCEPTANCE)

    assert metrics["raw"]["false_alarm_events"] == 1
    assert metrics["boundary_adjusted"]["false_alarm_events"] == 0
    assert metrics["boundary_adjusted"]["gust_recall"] == 1.0


def test_two_rate_replay_persistent_only_sustains_fast_entry():
    def sample(time_s, persistent_score=0.0, fast=False):
        return detector.FastSample(
            time_s, np.zeros(2), np.asarray((3.0, 0.0)) if fast else np.zeros(2),
            False, "calm", "calm",
            False, "A", "nominal", None,
            np.asarray((persistent_score ** 0.5, 0.0)),
        )

    control = [[
        sample(0.0, 100.0), sample(0.01, 100.0),
        sample(0.04, 100.0), sample(0.07, 40.0),
    ]]
    imu = [[
        sample(0.0, fast=True), sample(0.02), sample(0.06), sample(0.10),
    ]]

    alarms = _two_rate_alarm_sequences(
        control, imu, fast_threshold=4.0,
        persistent_threshold=50.0, clear_dwell_s=0.05,
    )[0][1]

    assert alarms == [True, True, True, False]
    assert not any(_two_rate_alarm_sequences(
        control, [[sample(time_s) for time_s in (0.0, 0.02, 0.06)]],
        fast_threshold=4.0, persistent_threshold=50.0, clear_dwell_s=0.05,
    )[0][1])


def test_moving_confirmation_rejects_spike_and_latches_two_samples():
    def sample(time_s, score, transition=False):
        return detector.FastSample(
            time_s, np.zeros(2), np.asarray((score ** 0.5, 0.0)),
            False, "calm", "calm", transition, "A", "moving", None,
        )

    spike = [[sample(0.0, 100.0), sample(0.004, 0.0)]]
    pair = [[
        sample(0.0, 100.0), sample(0.004, 100.0), sample(0.008, 0.0),
    ]]

    assert _two_rate_alarm_sequences(
        [], spike, 90.0, float("inf"), 0.05, confirmation=(2, 3),
    )[0][1] == [False, False]
    assert _two_rate_alarm_sequences(
        [], pair, 90.0, float("inf"), 0.05, confirmation=(2, 3),
    )[0][1] == [False, True, True]
    transition_pair = [[
        sample(0.0, 200.0, True), sample(0.004, 200.0, True),
    ]]
    assert _two_rate_alarm_sequences(
        [], transition_pair, 90.0, float("inf"), 0.05,
        confirmation=(2, 3), transition_scale=2.0,
    )[0][1] == [False, True]


def test_moving_persistent_effort_removes_command_acceleration():
    assert np.allclose(
        _persistent_effort(
            FlightModeXY.MOVING,
            np.asarray((9.0, 9.0)),
            np.asarray((2.0, -1.0)),
            np.asarray((3.5, -4.0)),
        ),
        (1.5, -3.0),
    )


def test_moving_rollout_uses_predictions_across_the_horizon():
    class Model:
        config = type("Config", (), {"na": 1, "nb": 0, "include_inputs": True})()

        @staticmethod
        def predict(y_lags, _u_lags):
            return y_lags[0]

    prediction = _rolling_prediction(
        Model(),
        [np.asarray((float(index), 0.0)) for index in range(20)],
        [np.zeros(2) for _ in range(20)],
        np.zeros(2),
        3,
    )

    assert np.allclose(prediction, (17.0, 0.0))


def test_detector_sample_keeps_fast_residual_separate_from_rollout():
    sample = replace(
        _sample(0, (3.0, 0.0), True, "wind_gust"),
        residual=np.asarray((1.0, 0.0)),
        fast_residual=np.asarray((2.0, 0.0)),
    )

    assert np.allclose(detector._attribute(sample, "residual"), (1.0, 0.0))
    assert np.allclose(detector._attribute(sample, "fast_residual"), (2.0, 0.0))


def test_persistent_cusum_calibration_forgets_nominal_bias():
    sequence = [
        replace(
            _sample(i, (0.0, 0.0), False, "calm"),
            persistent_evidence=np.asarray((1.0, 0.0)),
        )
        for i in range(1000)
    ]

    threshold = _nominal_cusum_threshold(
        [sequence], 0.5, 4.0, 1.0, "persistent_evidence",
    )

    assert threshold < 25.0


def test_cusum_calibration_exposes_nominal_quantile_candidates():
    sequence = [
        _sample(index, (0.0, 0.0), False, "calm") for index in range(100)
    ] + [
        _sample(100 + index, (2.0, 0.0), False, "calm")
        for index in range(5)
    ]

    quantile = _nominal_cusum_threshold(
        [sequence], 0.5, 4.0, 1.0, quantile=0.99,
    )
    maximum = _nominal_cusum_threshold([sequence], 0.5, 4.0, 1.0)

    assert quantile < maximum


def test_tuning_thresholds_use_separate_nominal_calibration_sequences():
    validation = [[
        _sample(0, (0.0, 0.0), False, "calm"),
        _sample(1, (5.0, 0.0), True, "wind_gust"),
    ]]
    calibration = [[
        _sample(i, (3.0, 0.0), False, "calm") for i in range(10)
    ]]

    config, _ = _tune_mode(validation, calibration)

    assert config.mahalanobis_high_threshold >= 9.0


def test_tuning_considers_allowed_false_alarms_when_no_candidate_passes(monkeypatch):
    samples = [
        _sample(index, (float(index + 1), 0.0), False, "calm")
        for index in range(3)
    ]

    def metrics(_sequences, config, _acceptance):
        permissive = config.mahalanobis_low_threshold < 9.0
        return {
            "pass": False,
            "missed_events": 1 if permissive else 5,
            "false_alarm_events": 1 if permissive else 0,
            "false_alarms_per_hour": 5.0 if permissive else 0.0,
            "missed_strong_events": 0,
            "event_recall": 0.8 if permissive else 0.0,
            "gust_recall": 0.8 if permissive else 0.0,
            "precision": 0.8,
            "recall": 0.8,
            "gust_latency_median_ms": 0.0,
            "gust_latency_p95_ms": 0.0,
            "latency_p95_ms": 0.0,
            "f1": 1.0,
        }

    monkeypatch.setattr(detector, "_evaluate", metrics)

    config, selected = _tune_mode([samples])

    assert config.mahalanobis_low_threshold < 9.0
    assert selected["false_alarms_per_hour"] < 6.0
    assert selected["selection_status"] == "diagnostic_no_feasible_candidate"


def test_tuning_rejects_candidate_over_false_alarm_budget(monkeypatch):
    samples = [
        _sample(index, (float(index + 1), 0.0), False, "calm")
        for index in range(3)
    ]

    def metrics(_sequences, config, _acceptance):
        permissive = config.mahalanobis_low_threshold < 9.0
        return {
            "pass": False,
            "missed_events": 0 if permissive else 2,
            "false_alarm_events": 1 if permissive else 0,
            "false_alarms_per_hour": 7.0 if permissive else 0.0,
            "missed_strong_events": 0,
            "event_recall": 1.0,
            "gust_recall": 1.0,
            "precision": 1.0,
            "recall": 1.0,
            "gust_latency_median_ms": 0.0,
            "gust_latency_p95_ms": 0.0,
            "latency_p95_ms": 0.0,
            "f1": 1.0,
        }

    monkeypatch.setattr(detector, "_evaluate", metrics)

    config, selected = _tune_mode([samples])

    assert config.mahalanobis_low_threshold >= 9.0
    assert selected["false_alarms_per_hour"] < 6.0


def test_parallel_candidate_evaluation_matches_serial():
    sequences = [[
        _sample(0, (0.0, 0.0), False, "calm"),
        _sample(1, (3.0, 0.0), True, "wind_gust"),
    ]]
    configs = [
        DetectorConfig(
            4.0, high, 0.5, 10.0, 4.0, 4.0, 10.0, False, 1.0, False,
        )
        for high in (5.0, 10.0)
    ]

    serial = _evaluate_candidates(
        sequences, configs, detector.DEFAULT_ACCEPTANCE, workers=1,
    )
    parallel = _evaluate_candidates(
        sequences, configs, detector.DEFAULT_ACCEPTANCE, workers=2,
    )

    assert parallel == serial


def test_tuning_selects_a_safe_intermediate_high_threshold(monkeypatch):
    samples = [
        _sample(index, (float(index + 1), 0.0), False, "calm")
        for index in range(3)
    ]

    def metrics(_sequences, config, _acceptance):
        selected = (
            config.mahalanobis_low_threshold
            < config.mahalanobis_high_threshold
            < 9.0
        )
        return {
            "pass": selected,
            "missed_events": 0 if selected else 1,
            "false_alarm_events": 0,
            "false_alarms_per_hour": 0.0,
            "missed_strong_events": 0,
            "event_recall": 1.0,
            "gust_recall": 1.0,
            "precision": 1.0,
            "recall": 1.0,
            "gust_latency_median_ms": 0.0,
            "gust_latency_p95_ms": 0.0,
            "latency_p95_ms": 0.0,
            "f1": 1.0,
        }

    monkeypatch.setattr(detector, "_evaluate", metrics)

    config, selected = _tune_mode([samples])

    assert config.mahalanobis_low_threshold < config.mahalanobis_high_threshold < 9.0
    assert selected["pass"] is True


def test_fast_threshold_is_scheduled_during_command_transition():
    config = DetectorConfig(
        4.0, 100.0, 10.0, 100.0, 3.0, 100.0, 100.0, False, 4.0, False,
    )
    sample = replace(
        _sample(0, (11.0, 0.0), False, "calm"),
        acceleration=np.zeros(2), reference_transition=True,
    )

    assert _run_detector([sample], config) == [False]


def test_auc_handles_separation_and_ties():
    assert _auc(np.asarray([0.0, 1.0]), np.asarray([2.0, 3.0])) == 1.0
    assert _auc(np.asarray([1.0, 1.0]), np.asarray([1.0, 1.0])) == 0.5


def test_evidence_diagnostics_separate_vehicles():
    samples = [
        replace(_sample(0, (0.0, 0.0), False, "calm"), source_vehicle="A"),
        replace(_sample(1, (2.0, 0.0), True, "wind_steady"), source_vehicle="A"),
        replace(_sample(2, (2.0, 0.0), False, "calm"), source_vehicle="B"),
        replace(_sample(3, (0.0, 0.0), True, "wind_steady"), source_vehicle="B"),
    ]

    vehicles = _evidence_diagnostics(
        [samples],
    )["command_acceleration"]["by_vehicle"]

    assert vehicles["A"]["auc"] == 1.0
    assert vehicles["B"]["auc"] == 0.0


def test_causal_attitude_baseline_freezes_on_shift():
    sequence = [
        _sample(index, (0.0, 0.0), False, "calm") for index in range(5)
    ] + [
        _sample(index, (3.0, 0.0), True, "wind_steady")
        for index in range(5, 10)
    ]

    transformed = _with_causal_attitude(
        [sequence], (np.zeros(2), np.eye(2)), 4.0,
    )[0]

    assert np.allclose(transformed[4].causal_attitude_shift, 0.0)
    assert np.allclose(transformed[-1].causal_attitude_shift, (3.0, 0.0))
