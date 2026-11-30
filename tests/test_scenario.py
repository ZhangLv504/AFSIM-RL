from pathlib import Path

from afsim_rl.scenario import ScenarioRunManager
from afsim_rl.train.make_env import prepare_scenario


def test_episode_scenario_has_seed_and_long_enough_end_time(tmp_path: Path) -> None:
    project_root = Path(__file__).resolve().parents[1]
    template = project_root / "scenarios" / "air_to_air_1v1" / "probe_1v1_engage.txt"
    run = ScenarioRunManager(project_root, template, tmp_path).create(seed=1234, max_steps=40, step_interval=0.5)
    text = run.scenario_path.read_text(encoding="utf-8")
    assert "random_seed 1234" in text
    assert "end_time 20.500 sec" in text


def test_l2_scenario_uses_verified_eight_kilometre_evade_window() -> None:
    text = prepare_scenario("l2").read_text(encoding="utf-8")
    assert "opponent_mode       l2" in text
    assert "opponent_evade_range 8 km" in text
    assert "max_in_flight 2" in text
    assert "fire_max_range         60 km" in text
    assert "fire_max_off_boresight 60 deg" in text
    assert "weapon_pressure_range   8 km" in text
    assert "radius_and_pk 10.0 m 1.0" in text
