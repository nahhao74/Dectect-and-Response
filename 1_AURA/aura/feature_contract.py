from __future__ import annotations

from dataclasses import fields
from pathlib import Path
from typing import Any

import yaml

from .interfaces import AuraInput


def load_feature_contract(path: Path | str) -> dict[str, Any]:
    """Load the fixed, runtime-available feature contract for VARX training."""
    document = yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}
    runtime_fields = {field.name for field in fields(AuraInput)}
    groups = ("target", "exogenous_inputs")
    if document.get("sample_rate_hz") != 100 or not all(group in document for group in groups):
        raise ValueError("feature contract must define 100 Hz target and exogenous inputs")
    for group in groups:
        spec = document[group]
        signals = spec.get("signals", [])
        if spec.get("frame") != "body_flu" or spec.get("unit") != "m_s" or len(signals) != 2:
            raise ValueError(f"{group} must contain two body_flu velocity signals")
        for signal in signals:
            field = signal.get("runtime_field")
            if field not in runtime_fields or not signal.get("dataset_column"):
                raise ValueError(f"{group} contains an unavailable signal: {field}")
    return document
