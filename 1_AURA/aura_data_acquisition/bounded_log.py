from __future__ import annotations

import threading
from pathlib import Path
from typing import BinaryIO


class BoundedLogDrainer(threading.Thread):
    def __init__(self, stream: BinaryIO, path: Path, max_bytes: int, generations: int = 2) -> None:
        super().__init__(daemon=True)
        self.stream = stream
        self.path = path
        self.max_bytes = max(1024, int(max_bytes))
        self.generations = max(1, int(generations))
        self.error: str = ""

    def _rotate(self) -> None:
        oldest = self.path.with_suffix(self.path.suffix + f".{self.generations}")
        try:
            oldest.unlink()
        except FileNotFoundError:
            pass
        for index in range(self.generations - 1, 0, -1):
            src = self.path.with_suffix(self.path.suffix + f".{index}")
            dst = self.path.with_suffix(self.path.suffix + f".{index + 1}")
            if src.exists():
                try:
                    src.replace(dst)
                except OSError:
                    pass
        if self.path.exists():
            try:
                self.path.replace(self.path.with_suffix(self.path.suffix + ".1"))
            except OSError:
                pass

    def run(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        output = None
        try:
            output = self.path.open("ab", buffering=0)
            while True:
                chunk = self.stream.read(4096)
                if not chunk:
                    break
                if output.tell() + len(chunk) > self.max_bytes:
                    output.close()
                    self._rotate()
                    output = self.path.open("wb", buffering=0)
                output.write(chunk)
        except Exception as exc:
            self.error = repr(exc)
        finally:
            if output is not None:
                output.close()
