from pathlib import Path

from aura import load_feature_contract


def test_feature_contract_locks_nominal_body_flu_varx_signals():
    root = Path(__file__).resolve().parents[1]
    contract = load_feature_contract(root / "config" / "feature_map.yaml")

    assert contract["training_selection"]["allowed_stages"] == [
        "01_hover_nominal", "02_moving_nominal",
    ]
    assert [item["runtime_field"] for item in contract["target"]["signals"]] == [
        "vx_meas_body_flu_m_s", "vy_meas_body_flu_m_s",
    ]
    assert [item["runtime_field"] for item in contract["exogenous_inputs"]["signals"]] == [
        "vx_ref_body_flu_m_s", "vy_ref_body_flu_m_s",
    ]
