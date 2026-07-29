import io
from pathlib import Path

from aura_data_acquisition.bounded_log import BoundedLogDrainer


def test_bounded_log_rotates(tmp_path: Path):
    stream = io.BytesIO(b"x" * 10000)
    drainer = BoundedLogDrainer(stream, tmp_path / "p.log", max_bytes=2048, generations=2)
    drainer.run()
    assert (tmp_path / "p.log").exists()
    assert (tmp_path / "p.log.1").exists()
    assert (tmp_path / "p.log").stat().st_size <= 4096
