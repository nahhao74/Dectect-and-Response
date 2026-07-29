from aura_data_acquisition import orchestrator


def test_stack_readiness_failure_is_retried_once(tmp_path, monkeypatch) -> None:
    starts = iter((10, 0))
    commands = []

    def fake_run(command, *_args, **_kwargs):
        commands.append(command[-1])
        return next(starts) if command[-1] == "start_multivehicle_stack.sh" else 0

    monkeypatch.setattr(orchestrator, "_run_bounded_wait", fake_run)
    monkeypatch.setattr(orchestrator.time, "sleep", lambda _seconds: None)

    orchestrator._start_stack(
        {}, {}, tmp_path,
        {"maximum_process_log_mib": 1, "process_log_generations": 1},
    )

    assert commands == [
        "stop_stack.sh", "start_multivehicle_stack.sh",
        "stop_stack.sh", "start_multivehicle_stack.sh",
    ]
