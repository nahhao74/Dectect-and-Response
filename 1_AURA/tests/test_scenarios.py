from pathlib import Path

import yaml

from aura_data_acquisition.orchestrator import (
    _apply_motion_override,
    _apply_wind_override,
)
from aura_data_acquisition.scenario_builder import (
    MOVING_COMMAND_PROFILES,
    MOVING_SPEEDS_M_S,
    build_all,
    build_combined_shadow,
    build_hover_capability,
    build_hover_shadow,
    build_moving_shadow,
    build_random_xy_shadow,
    build_strong_wind_shadow,
)


def test_strong_wind_shadow_balances_force_motion_and_vehicle():
    scenarios = build_strong_wind_shadow()

    assert len(scenarios) == 18
    assert all(
        scenario["command_frame"] == "sparrow_visual_flu"
        for scenario in scenarios
    )
    assert {scenario["force_level_n"] for scenario in scenarios} == {5.0, 10.0, 15.0}
    assert {scenario["motion_axes"] for scenario in scenarios} == {"vx", "vy", "vx_vy"}
    for force_n in (5.0, 10.0, 15.0):
        for motion in ("vx", "vy", "vx_vy"):
            rows = [
                scenario for scenario in scenarios
                if scenario["force_level_n"] == force_n
                and scenario["motion_axes"] == motion
            ]
            assert {scenario["assignment"] for scenario in rows} == {"A", "B"}
            assert all(scenario["tuning_eligible"] is False for scenario in rows)


def test_realistic_strong_wind_is_seeded_force_and_torque():
    kwargs = {
        "turbulence_parallel_fraction": 0.12,
        "turbulence_cross_fraction": 0.08,
        "torque_lever_arm_m": 0.02,
    }
    first = build_strong_wind_shadow(**kwargs)
    second = build_strong_wind_shadow(**kwargs)

    assert first == second
    for scenario in first:
        events = scenario["disturbance"]["events"]
        assert len(events) == 4
        assert all(
            event["profile"]["type"] == "band_limited_random"
            for event in events[1:]
        )
        assert any(any(event["torque_nm"]) for event in events)


def test_hover_capability_reaches_motor_ceiling_for_both_vehicles_and_four_directions():
    scenarios = build_hover_capability()

    assert len(scenarios) == 8
    assert {scenario["assignment"] for scenario in scenarios} == {"A", "B"}
    assert {scenario["disturbance_axis"] for scenario in scenarios} == {
        "0deg", "90deg", "180deg", "270deg",
    }
    for scenario in scenarios:
        event = scenario["disturbance"]["events"][0]
        assert scenario["control_mode"] == "position_hold"
        assert scenario["command_body_flu"] == {
            "vx_m_s": 0.0, "vy_m_s": 0.0,
            "vz_m_s": 0.0, "yaw_rate_rad_s": 0.0,
        }
        assert scenario["capability_probe"]["enabled"] is True
        assert scenario["tuning_eligible"] is False
        assert event["rise_seconds"] == 35.0
        assert scenario["safety"]["max_tilt_deg"] == 58.0
        assert round(sum(value * value for value in event["force_n"]) ** 0.5) == 35


def test_runtime_wind_override_preserves_direction_and_updates_snapshot():
    document = {
        "disturbance_envelope": {},
        "scenarios": [{
            "force_level_n": 1.0,
            "disturbance": {"events": [{"force_n": [0.6, 0.8, 0.0]}]},
        }],
    }

    result = _apply_wind_override(document, 2.0, None)

    assert result["scenarios"][0]["disturbance"]["events"][0]["force_n"] == [
        1.2, 1.6, 0.0,
    ]
    assert result["scenarios"][0]["force_level_n"] == 2.0
    assert result["disturbance_envelope"]["generated_maximum_force_n"] == 2.0


def test_runtime_motion_override_updates_command_and_timing():
    document = {"scenarios": [{
        "command_body_flu": {
            "vx_m_s": 0.65, "vy_m_s": 0.0, "yaw_rate_rad_s": 0.0,
        },
        "command_profiles": {"vx": {"type": "trapezoid"}},
        "settle_seconds": 3.0,
        "evaluate_seconds": 12.0,
        "recovery_seconds": 4.0,
    }]}

    result = _apply_motion_override(
        document, 0.4, -0.3, 0.1, 2.0, 10.0, 3.0,
    )
    scenario = result["scenarios"][0]

    assert scenario["command_body_flu"] == {
        "vx_m_s": 0.4, "vy_m_s": -0.3, "yaw_rate_rad_s": 0.1,
    }
    assert scenario["command_speed_m_s"] == 0.5
    assert scenario["command_profile_kind"] == "constant"
    assert scenario["command_profiles"] == {}
    assert (
        scenario["settle_seconds"], scenario["evaluate_seconds"],
        scenario["recovery_seconds"],
    ) == (2.0, 10.0, 3.0)


def test_scenarios_are_wind_only(tmp_path: Path):
    outputs = build_all(tmp_path)
    assert len(outputs) == 6
    for path in outputs:
        doc = yaml.safe_load(path.read_text())
        assert doc["expected_scenario_count"] == len(doc["scenarios"])
        assert doc["target_vehicle"]["model_name"] == "sparrow_6cam"
        for scenario in doc["scenarios"]:
            assert "vibration" not in scenario["disturbance_class"].lower()
            assert scenario["aura_mode"] in {"HOVER", "MOVING"}
            for event in scenario["disturbance"]["events"]:
                assert event["torque_nm"] == [0.0, 0.0, 0.0]
                assert "vibration" not in event["disturbance_class"].lower()


def test_validation_and_holdout_do_not_confound_mode_or_wind_class_with_vehicle(
    tmp_path: Path,
):
    documents = {
        path.name: yaml.safe_load(path.read_text())
        for path in build_all(tmp_path)
    }
    for filename in (
        "scenarios_aura_validation.yaml",
        "scenarios_aura_holdout.yaml",
    ):
        scenarios = documents[filename]["scenarios"]
        for mode in ("HOVER", "MOVING"):
            classes = {
                scenario["disturbance_class"]
                for scenario in scenarios
                if scenario["aura_mode"] == mode
            }
            for disturbance_class in classes:
                assignments = {
                    scenario["assignment"]
                    for scenario in scenarios
                    if scenario["aura_mode"] == mode
                    and scenario["disturbance_class"] == disturbance_class
                }
                assert assignments == {"A", "B"}


def test_moving_splits_cover_command_profiles_and_speeds(tmp_path: Path):
    documents = {
        path.name: yaml.safe_load(path.read_text())
        for path in build_all(tmp_path)
    }
    for filename in (
        "scenarios_aura_moving_nominal.yaml",
        "scenarios_aura_moving_wind.yaml",
        "scenarios_aura_validation.yaml",
        "scenarios_aura_holdout.yaml",
    ):
        scenarios = [
            scenario
            for scenario in documents[filename]["scenarios"]
            if scenario["aura_mode"] == "MOVING"
        ]
        assert {scenario["command_profile_kind"] for scenario in scenarios} == set(
            MOVING_COMMAND_PROFILES
        )
        assert {scenario["command_speed_m_s"] for scenario in scenarios} == set(
            MOVING_SPEEDS_M_S
        )

    wind_train = documents["scenarios_aura_moving_wind.yaml"]["scenarios"]
    for disturbance_class in ("wind_gust", "wind_steady", "wind_ramp"):
        rows = [
            scenario
            for scenario in wind_train
            if scenario["disturbance_class"] == disturbance_class
        ]
        assert {scenario["command_profile_kind"] for scenario in rows} == set(
            MOVING_COMMAND_PROFILES
        )
        assert {scenario["command_speed_m_s"] for scenario in rows} == set(
            MOVING_SPEEDS_M_S
        )

    nominal_by_pair = {
        scenario["pair_id"]: scenario
        for scenario in documents["scenarios_aura_moving_nominal.yaml"]["scenarios"]
    }
    assert len(nominal_by_pair) == len(wind_train) == 54
    for wind in wind_train:
        calm = nominal_by_pair[wind["pair_id"]]
        for field in (
            "assignment",
            "reference_seed",
            "command_body_flu",
            "command_profiles",
            "command_profile_kind",
            "command_speed_m_s",
            "command_direction_deg",
        ):
            assert wind[field] == calm[field]


def test_hover_shadow_is_balanced_and_uses_new_seeds():
    scenarios = build_hover_shadow()

    assert len(scenarios) == 16
    assert {scenario["aura_mode"] for scenario in scenarios} == {"HOVER"}
    assert {
        vehicle: sum(scenario["assignment"] == vehicle for scenario in scenarios)
        for vehicle in ("A", "B")
    } == {"A": 8, "B": 8}
    assert {
        scenario["disturbance_class"] for scenario in scenarios
    } == {"calm", "wind_gust", "wind_steady", "wind_ramp"}
    assert min(scenario["reference_seed"] for scenario in scenarios) >= 170001


def test_moving_shadow_is_balanced_and_uses_new_seeds():
    scenarios = build_moving_shadow()
    alternate = build_moving_shadow(seed_offset=10_000)

    assert len(scenarios) == 16
    assert {scenario["aura_mode"] for scenario in scenarios} == {"MOVING"}
    assert {
        vehicle: sum(scenario["assignment"] == vehicle for scenario in scenarios)
        for vehicle in ("A", "B")
    } == {"A": 8, "B": 8}
    assert {
        scenario["disturbance_class"] for scenario in scenarios
    } == {"calm", "wind_gust", "wind_steady", "wind_ramp"}
    assert min(scenario["reference_seed"] for scenario in scenarios) >= 180001
    assert all(
        changed["reference_seed"] - original["reference_seed"] == 10_000
        for original, changed in zip(scenarios, alternate)
    )


def test_combined_shadow_alternates_frozen_modes():
    scenarios = build_combined_shadow(seed_offset=20_000)

    assert len(scenarios) == 32
    assert [scenario["aura_mode"] for scenario in scenarios[:4]] == [
        "HOVER", "MOVING", "HOVER", "MOVING",
    ]
    assert {
        scenario["disturbance_class"] for scenario in scenarios
    } == {"calm", "wind_gust", "wind_steady", "wind_ramp"}


def test_random_xy_shadow_is_paired_reproducible_and_axis_balanced():
    scenarios = build_random_xy_shadow()

    assert len(scenarios) == 12
    assert build_random_xy_shadow() == scenarios
    assert {
        motion: sum(scenario["motion_axes"] == motion for scenario in scenarios)
        for motion in ("vx", "vy", "vx_vy")
    } == {"vx": 4, "vy": 4, "vx_vy": 4}
    assert {
        vehicle: sum(scenario["assignment"] == vehicle for scenario in scenarios)
        for vehicle in ("A", "B")
    } == {"A": 6, "B": 6}
    for scenario in scenarios:
        command = scenario["command_body_flu"]
        assert "yaw_ned_rad" not in scenario
        assert command["vz_m_s"] == command["yaw_rate_rad_s"] == 0.0
        assert (command["vx_m_s"] != 0.0) == (scenario["motion_axes"] != "vy")
        assert (command["vy_m_s"] != 0.0) == (scenario["motion_axes"] != "vx")
        assert 0.8 <= scenario["force_level_n"] <= 2.8
