from pathlib import Path

from aura_data_acquisition.common import load_yaml
from aura_data_acquisition.orchestrator import _collector_command


def test_collector_runs_from_aura_package() -> None:
    root = Path(__file__).resolve().parents[1]
    command = _collector_command(
        "A",
        "train",
        root / "scenarios/scenarios_aura_hover_nominal.yaml",
        root / "data/test-output",
        load_yaml(root / "config/aura_collection.yaml"),
        False,
    )

    assert command[:4] == ["ros2", "run", "aura_data_acquisition", "collect_vehicle"]
    assert "px4_rl_vxy_lut_dataset" not in command


def test_step1_system_identity_is_explicit() -> None:
    root = Path(__file__).resolve().parents[1]
    config = load_yaml(root / "config/aura_collection.yaml")

    assert config["vehicle_mass_kg"] == 2.3
    assert config["payload_mass_kg"] == 0.0
    assert config["sensor_calibration_policy"] == "px4_sitl_default"
    assert config["expected_timestamp_domain"] == "boot"
    assert config["coordinate_frame_contract"] == "body_flu"


def test_stack_scripts_share_the_configured_runtime_root() -> None:
    root = Path(__file__).resolve().parents[1]
    expected = str(load_yaml(root / "config/aura_collection.yaml")["stack_runtime_root"])

    for name in (
        "start_vehicle.sh",
        "start_shared_agent.sh",
        "stop_stack.sh",
        "diagnose_imu.sh",
    ):
        assert f"AURA_RUNTIME_ROOT:-{expected}" in (root / "scripts" / name).read_text()

    stop_script = (root / "scripts/stop_stack.sh").read_text()
    assert "sim_world_[ab]" in stop_script
    assert "MicroXRCEAgent udp4 -p ${AGENT_PORT}" in stop_script
