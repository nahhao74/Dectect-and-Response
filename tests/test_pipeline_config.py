from pathlib import Path

import yaml

from scripts.pipeline_config import (
    load_config,
    materialize_aura_config,
    shell_environment,
)


def test_single_config_maps_every_pipeline_stage(tmp_path: Path):
    root = Path(__file__).resolve().parents[1]
    source = root / "config/pipeline_runtime.yaml"
    config = load_config(source)
    aura_config = materialize_aura_config(
        config, root, tmp_path / "aura_collection.yaml",
    )
    environment = shell_environment(config, root, aura_config)

    assert environment["PIPELINE_SCENARIO_DIR"].endswith(
        "random_xy_shadow_scenarios_04",
    )
    assert environment["AURA_MOVING_FAST_THRESHOLD"] > 0.0
    assert environment["WISE_MOVING_OBSERVER"] == "HGDO"
    assert environment["WISE_MOVING_HGDO_DISTURBANCE_LIMIT_M_S2"] == 8.0
    assert environment["WISE_MOVING_HGDO_DISTURBANCE_RATE_LIMIT_M_S3"] == 60.0
    assert environment["WISE_MOVING_HGDO_OUTPUT_GAIN"] == 1.0
    assert environment["WISE_MOVING_UIO_BANDWIDTH_RAD_S"] == 70.0
    assert environment["WISE_MOVING_UIO_OUTPUT_GAIN"] == 1.50
    assert environment["AEGIS_MOVING_GAIN"] == 1.2
    assert environment["AEGIS_MOVING_FAST_GAIN"] == 0.4
    assert environment["AEGIS_MOVING_VELOCITY_FEEDBACK_GAIN_S_INV"] == 0.8
    assert environment["AEGIS_MOVING_VELOCITY_INTEGRAL_GAIN_S2_INV"] == 0.2
    assert environment["AEGIS_MOVING_VELOCITY_INTEGRAL_LIMIT_M"] == 0.6
    assert environment["AEGIS_MOVING_FAST_DURATION_S"] == 0.8
    assert environment["AEGIS_MOVING_VELOCITY_DERIVATIVE_GAIN"] == 0.05
    assert (
        environment["AEGIS_MOVING_VELOCITY_DERIVATIVE_FILTER_TAU_S"] == 0.15
    )
    assert environment["AEGIS_MAX_COMPENSATION_M_S2"] == 2.5
    assert environment["AEGIS_ALLOW_BACKUP"] == 0
    assert environment["AEGIS_OBSERVER_NORM_LIMIT_M_S2"] == 8.0
    assert environment["AEGIS_ACCELERATION_AXIS_LIMIT_M_S2"] == 2.0
    assert environment["AEGIS_ACCELERATION_NORM_LIMIT_M_S2"] == 2.5
    assert environment["AEGIS_ACCELERATION_FALL_RATE_LIMIT_M_S3"] == 10.0
    assert environment["AEGIS_FILTER_ALPHA"] == 0.6
    assert environment["PIPELINE_LIVE_PLOT_REFRESH_MS"] == 500
    assert environment["PIPELINE_CAPABILITY_MAXIMUM_FORCE_N"] == 35.0
    assert environment["PIPELINE_CAPABILITY_PX4_TILT_LIMIT_DEG"] == 60
    assert environment["PIPELINE_CAPABILITY_DIRECTIONS_DEG"] == "0.0 90.0 180.0 270.0"
    assert environment["PIPELINE_STRONG_WIND_FORCE_LEVELS_N"] == "5.0 10.0 15.0"
    assert environment["PIPELINE_STRONG_WIND_SEED_OFFSET"] == 10000
    assert environment["PIPELINE_STRONG_WIND_TURBULENCE_PARALLEL_FRACTION"] == 0.12
    assert environment["PIPELINE_STRONG_WIND_TURBULENCE_CROSS_FRACTION"] == 0.08
    assert environment["PIPELINE_STRONG_WIND_TORQUE_LEVER_ARM_M"] == 0.02

    materialized = yaml.safe_load(aura_config.read_text(encoding="utf-8"))
    assert materialized["workspace"] == config["paths"]["workspace_root"]
    assert materialized["px4_dir"] == config["paths"]["px4_root"]
    assert materialized["control_hz"] == 100.0
    assert materialized["collector"]["hard_max_tilt_deg"] == 60.0


def test_full_comparison_uses_configured_wise_observer():
    root = Path(__file__).resolve().parents[1]
    runner = (root / "scripts/run_full_pipeline_comparison.sh").read_text()

    assert 'observer="$WISE_OBSERVER"' in runner
    assert 'observer_topic="${observer,,}"' in runner
    assert 'observer="UIO"' not in runner
