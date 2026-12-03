import sys
from types import SimpleNamespace

import pytest

from afsim_rl.env.neutral_delivery_env import DEFAULT_MISSION, DEFAULT_PLUGIN_DIR, AfsimNeutralDeliveryEnv, DeliveryCase
from tools import benchmark_neutral_delivery_parallel as parallel


requires_delivery_engine = pytest.mark.skipif(
    not (
        sys.platform == "win32"
        and DEFAULT_MISSION.is_file()
        and (DEFAULT_PLUGIN_DIR / "wsf_neutral_delivery.dll").is_file()
    ),
    reason="Windows, AFSIM SDK mission and the neutral delivery Release plugin are required",
)


def test_delivered_episode_counts_as_failed_if_mission_exits_nonzero(monkeypatch, tmp_path):
    class StubEnv:
        def __init__(self, *, observe_process, **_kwargs):
            observe_process(SimpleNamespace(returncode=7))

        def __enter__(self):
            return self

        def __exit__(self, *_exc):
            pass

    monkeypatch.setattr(parallel, "AfsimNeutralDeliveryEnv", StubEnv)
    monkeypatch.setattr(parallel, "evaluate_policy", lambda *_args: {"episodes": [{"outcome": "delivered"}]})
    sampler = SimpleNamespace(track=lambda _process: None)
    result = parallel.run_episode(
        4000,
        mission=DEFAULT_MISSION,
        plugin_dir=DEFAULT_PLUGIN_DIR,
        run_root=tmp_path,
        sampler=sampler,
    )
    assert result["engine_exit_code"] == 7
    assert result["outcome"] == "engine_error"


def test_incomplete_trace_is_not_counted_as_verified(tmp_path):
    (tmp_path / "mission.stdout.log").write_bytes(b"NEUTRAL_DELIVERY state 0\n")
    (tmp_path / "mission.stderr.log").write_bytes(b"")
    episode = {"outcome": "delivered", "steps": 1, "run_directory": str(tmp_path)}
    parallel.verify_engine_trace(episode)
    assert episode["outcome"] == "invalid_trace"
    assert "trace_sha256" not in episode


@requires_delivery_engine
@pytest.mark.parametrize(("case", "steps_per_episode"), [(DeliveryCase(), 8), (parallel.TWO_STOP_BEND, 10)])
def test_parallel_batch_matches_serial_afsim_state_traces(tmp_path, case, steps_per_episode):
    read_working_set = parallel.windows_working_set_reader()
    seeds = [4000, 4001]
    serial = parallel.run_batch(
        seeds, 1, tmp_path / "serial", DEFAULT_MISSION, DEFAULT_PLUGIN_DIR, read_working_set, case=case
    )
    concurrent = parallel.run_batch(
        seeds, 2, tmp_path / "parallel", DEFAULT_MISSION, DEFAULT_PLUGIN_DIR, read_working_set, case=case
    )
    reference = {episode["seed"]: episode["trace_sha256"] for episode in serial["episodes"]}
    assert concurrent["failed"] == 0
    assert concurrent["verified_steps"] == len(seeds) * steps_per_episode
    assert not parallel.compare_serial(concurrent, reference)
    assert concurrent["memory"]["sampled_processes"] == 2
    assert concurrent["memory"]["peak_combined_working_set_bytes"] > concurrent["memory"]["peak_working_set_bytes"]


@requires_delivery_engine
def test_failed_observer_closes_mission(tmp_path):
    processes = []

    def observer(process):
        processes.append(process)
        raise ValueError("observer failed")

    with AfsimNeutralDeliveryEnv(run_root=tmp_path, observe_process=observer) as env:
        with pytest.raises(ValueError, match="observer failed"):
            env.reset(seed=4000)
    assert len(processes) == 1
    assert processes[0].poll() is not None
