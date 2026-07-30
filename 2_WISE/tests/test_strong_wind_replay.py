from wise.strong_wind_replay import _passes


def test_strong_wind_candidate_requires_low_saturation_at_every_force():
    metrics = {
        "overall": {
            "event_recall": 1.0,
            "nominal_noise_rms_m_s2": 0.1,
            "saturation_fraction": 0.01,
        },
        "by_force_n": {
            force: {"active_vector_rmse_m_s2": 0.5}
            for force in ("5", "10", "15")
        },
    }

    assert _passes(metrics)
    metrics["overall"]["saturation_fraction"] = 0.011
    assert not _passes(metrics)
