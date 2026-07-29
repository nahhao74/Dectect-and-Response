from aura_data_acquisition.common import subset_scenarios


def test_subset_balances_vehicles():
    doc = {
        "scenarios": [
            {"id": "a1", "assignment": "A"},
            {"id": "b1", "assignment": "B"},
            {"id": "a2", "assignment": "A"},
            {"id": "b2", "assignment": "B"},
        ]
    }
    out = subset_scenarios(doc, 1)
    assert len(out["scenarios"]) == 2
    assert out["expected_assignments"] == {"A": 1, "B": 1, "OVERLAP": 0}
