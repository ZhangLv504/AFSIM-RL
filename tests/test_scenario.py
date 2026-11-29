from pathlib import Path

from afsim_rl.scenario import ScenarioRunManager


def test_episode_scenario_has_seed_and_long_enough_end_time(tmp_path: Path) -> None:
    project_root = Path(__file__).resolve().parents[1]
    template = project_root / "scenarios" / "air_to_air_1v1" / "probe_1v1_engage.txt"
    run = ScenarioRunManager(project_root, template, tmp_path).create(seed=1234, max_steps=40, step_interval=0.5)
    text = run.scenario_path.read_text(encoding="utf-8")
    assert "random_seed 1234" in text
    assert "end_time 20.500 sec" in text
