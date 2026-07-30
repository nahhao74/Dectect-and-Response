import pytest

from aura_data_acquisition.collector import _validate_aegis_compensation_limit


def test_aegis_compensation_contract_accepts_candidate_and_rejects_above_cap():
    assert _validate_aegis_compensation_limit(2.5) == 2.5
    with pytest.raises(ValueError, match=r"\(0, 2\.5\]"):
        _validate_aegis_compensation_limit(2.5001)
