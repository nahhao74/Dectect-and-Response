from aura_data_acquisition.cpu_affinity import build_plan


def test_affinity_plan_has_both_uavs():
    plan = build_plan()
    assert plan.px4_a
    assert plan.px4_b
    assert plan.collector_a
    assert plan.collector_b
    assert plan.workload_all
