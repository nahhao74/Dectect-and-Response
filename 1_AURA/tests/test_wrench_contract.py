from pathlib import Path


def test_gazebo_transient_wrench_matches_physics_rate() -> None:
    root = Path(__file__).parents[1]
    collector_source = (
        root / "aura_data_acquisition" / "collector.py"
    ).read_text()
    bridge_source = (root / "scripts" / "start_vehicle.sh").read_text()

    config_source = (root / "config" / "aura_collection.yaml").read_text()
    topic = "/wrench"
    assert f'f"/world/{{self.world_name}}{topic}"' in collector_source
    assert f'{topic}@ros_gz_interfaces/msg/EntityWrench' in bridge_source
    assert "/wrench/persistent" not in collector_source + bridge_source
    assert "wrench_hz: 250.0" in config_source
    assert "self.wrench_timer = self.create_timer(" in collector_source
    assert "wrench_divider" not in collector_source
