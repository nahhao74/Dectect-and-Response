from pathlib import Path

import pytest

from aura_data_acquisition import dataset_merge
from aura_data_acquisition.orchestrator import (
    CollectionError,
    _capture_px4_parameter_snapshots,
)


def test_failed_validation_keeps_current(tmp_path: Path, monkeypatch) -> None:
    current = tmp_path / "current"
    current.mkdir()
    (current / "marker").write_text("known-good", encoding="utf-8")

    def fake_build(_campaign, output, *_args, **_kwargs):
        output.mkdir()
        (output / "marker").write_text("candidate", encoding="utf-8")
        return {"built": True}

    monkeypatch.setattr(dataset_merge, "build_dataset", fake_build)
    monkeypatch.setattr(
        "aura_data_acquisition.dataset_validate.validate_dataset",
        lambda *_args, **_kwargs: {"pass": False},
    )

    _, validation = dataset_merge.build_validated_dataset(
        tmp_path / "raw", current, tmp_path / "config.yaml",
        tmp_path / "signals.yaml", tmp_path / "scenarios",
        tmp_path / "thresholds.yaml", "smoke", overwrite=True,
    )

    assert validation == {"pass": False}
    assert (current / "marker").read_text(encoding="utf-8") == "known-good"
    assert not (tmp_path / "current.candidate").exists()


def test_px4_parameter_snapshots_are_frozen(tmp_path: Path) -> None:
    runtime = tmp_path / "runtime"
    stage = tmp_path / "stage"
    for vehicle in ("A", "B"):
        source = runtime / vehicle / "px4-parameters.txt"
        source.parent.mkdir(parents=True)
        source.write_text(
            f"MAV_SYS_ID {1 if vehicle == 'A' else 2}\n"
            "  + COM_FLIGHT_UUID [-1,483] : 93\n"
            "  + LND_FLIGHT_T_HI [-1,890] : 2\n"
            "  + LND_FLIGHT_T_LO [-1,891] : 100\n",
            encoding="utf-8",
        )
        (stage / vehicle).mkdir(parents=True)

    snapshots = _capture_px4_parameter_snapshots(runtime, stage)
    assert set(snapshots) == {"A", "B"}
    assert (stage / "A" / "px4_parameters.txt").is_file()

    source_a = runtime / "A" / "px4-parameters.txt"
    source_a.write_text(
        source_a.read_text(encoding="utf-8")
        .replace("COM_FLIGHT_UUID [-1,483] : 93", "COM_FLIGHT_UUID [-1,483] : 94")
        .replace("LND_FLIGHT_T_LO [-1,891] : 100", "LND_FLIGHT_T_LO [-1,891] : 200"),
        encoding="utf-8",
    )
    resumed = _capture_px4_parameter_snapshots(runtime, stage)
    assert resumed["A"]["sha256"] == snapshots["A"]["sha256"]

    source_b = runtime / "B" / "px4-parameters.txt"
    source_b.write_text(
        source_b.read_text(encoding="utf-8").replace("MAV_SYS_ID 2", "MAV_SYS_ID 99"),
        encoding="utf-8",
    )
    with pytest.raises(CollectionError, match="changed during campaign"):
        _capture_px4_parameter_snapshots(runtime, stage)
