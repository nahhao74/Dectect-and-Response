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
    assert environment["WISE_MOVING_UIO_BANDWIDTH_RAD_S"] == 70.0
    assert environment["WISE_MOVING_UIO_OUTPUT_GAIN"] == 1.50
    assert environment["AEGIS_MOVING_GAIN"] == 1.2
    assert environment["AEGIS_ACCELERATION_NORM_LIMIT_M_S2"] == 2.0
    assert environment["PIPELINE_LIVE_PLOT_REFRESH_MS"] == 500

    materialized = yaml.safe_load(aura_config.read_text(encoding="utf-8"))
    assert materialized["workspace"] == config["paths"]["workspace_root"]
    assert materialized["px4_dir"] == config["paths"]["px4_root"]
    assert materialized["control_hz"] == 100.0
    assert materialized["collector"]["hard_max_tilt_deg"] == 60.0
