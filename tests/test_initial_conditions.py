import json
import re
from pathlib import Path

import pytest

from afsim_rl.scenario import (
    INIT_PROFILES,
    ScenarioRunManager,
    render_initial_conditions,
    sample_initial_conditions,
)
from afsim_rl.scenario.initial_conditions import (
    format_lat,
    great_circle_distance,
    initial_bearing,
)

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DUEL_TEMPLATE = PROJECT_ROOT / "scenarios" / "air_to_air_1v1" / "duel_1v1.txt"


def _angle_diff(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


def test_same_seed_gives_identical_conditions_and_different_seeds_differ() -> None:
    first = sample_initial_conditions(36000)
    again = sample_initial_conditions(36000)
    other = sample_initial_conditions(36001)
    assert first == again
    assert first != other


def test_samples_stay_inside_design_ranges_over_many_seeds() -> None:
    profile = INIT_PROFILES["design"]
    for seed in range(500):
        c = sample_initial_conditions(seed)
        assert profile.range_km[0] <= c.range_km <= profile.range_km[1]
        for platform in (c.blue, c.red):
            assert profile.altitude_m[0] <= platform.altitude_m <= profile.altitude_m[1]
            assert profile.speed_mps[0] <= platform.speed_mps <= profile.speed_mps[1]
            assert 0.0 <= platform.heading_deg < 360.0
        # 红方实际位置与采样的距离/方位一致（球面往返误差 < 1 m / 0.01°）。
        distance = great_circle_distance(c.blue.lat_deg, c.blue.lon_deg, c.red.lat_deg, c.red.lon_deg)
        assert abs(distance - c.range_km * 1000.0) < 1.0
        bearing = initial_bearing(c.blue.lat_deg, c.blue.lon_deg, c.red.lat_deg, c.red.lon_deg)
        assert abs(_angle_diff(bearing, c.bearing_deg)) < 0.01
        # 双方都大致指向对方（±30° 航向扰动）。
        assert abs(_angle_diff(c.blue.heading_deg, c.bearing_deg)) <= 30.0 + 1e-6
        red_to_blue = initial_bearing(c.red.lat_deg, c.red.lon_deg, c.blue.lat_deg, c.blue.lon_deg)
        assert abs(_angle_diff(c.red.heading_deg, red_to_blue)) <= 30.0 + 1e-6


def test_samples_cover_all_bearing_quadrants() -> None:
    quadrants = {int(sample_initial_conditions(seed).bearing_deg // 90.0) for seed in range(100)}
    assert quadrants == {0, 1, 2, 3}


def test_format_lat_rounds_seconds_without_overflow() -> None:
    assert format_lat(39.0) == "39:00:00.00n"
    assert format_lat(-12.5) == "12:30:00.00s"
    assert format_lat(38.99999999) == "39:00:00.00n"


def test_render_rewrites_both_routes_and_headings_only() -> None:
    template = DUEL_TEMPLATE.read_text(encoding="utf-8")
    conditions = sample_initial_conditions(36000)
    rendered = render_initial_conditions(template, conditions)

    assert "39:13:00n" not in rendered  # 旧红方固定起点已被替换
    blue_type = re.search(r"(?ms)^platform_type RL_BLUE_FIGHTER.*?^end_platform_type", rendered).group(0)
    red_type = re.search(r"(?ms)^platform_type RL_RED_FIGHTER.*?^end_platform_type", rendered).group(0)
    assert f"altitude {conditions.blue.altitude_m:.1f} m speed {conditions.blue.speed_mps:.2f} m/s" in blue_type
    assert f"altitude {conditions.red.altitude_m:.1f} m speed {conditions.red.speed_mps:.2f} m/s" in red_type
    assert format_lat(conditions.red.lat_deg) in red_type

    blue_instance = re.search(r"(?ms)^platform BLUE1 .*?^end_platform", rendered).group(0)
    red_instance = re.search(r"(?ms)^platform RED1 .*?^end_platform", rendered).group(0)
    assert f"heading {conditions.blue.heading_deg:.4f} deg" in blue_instance
    assert f"heading {conditions.red.heading_deg:.4f} deg" in red_instance

    # 其余内容（传感器、武器、rl_bridge）保持不变：行数一致，且只有航路/航向行不同。
    assert len(rendered.splitlines()) == len(template.splitlines())
    changed = [
        new.strip()
        for old, new in zip(template.splitlines(), rendered.splitlines())
        if old != new
    ]
    assert len(changed) == 6
    assert all(line.startswith(("position ", "heading ")) for line in changed)


def test_render_fails_loudly_when_template_lacks_structure() -> None:
    with pytest.raises(ValueError):
        render_initial_conditions("random_seed 1\n", sample_initial_conditions(1))


def test_run_manager_design_profile_writes_conditions(tmp_path: Path) -> None:
    manager = ScenarioRunManager(PROJECT_ROOT, DUEL_TEMPLATE, tmp_path, init_profile="design")
    run = manager.create(seed=36000, max_steps=300, step_interval=1.0)
    assert run.initial_conditions == sample_initial_conditions(36000).to_dict()
    saved = json.loads((run.directory / "initial_conditions.json").read_text(encoding="utf-8"))
    assert saved == run.initial_conditions
    text = run.scenario_path.read_text(encoding="utf-8")
    assert "random_seed 36000" in text
    assert "39:13:00n" not in text


def test_run_manager_fixed_profile_keeps_template_geometry(tmp_path: Path) -> None:
    manager = ScenarioRunManager(PROJECT_ROOT, DUEL_TEMPLATE, tmp_path)
    run = manager.create(seed=36000, max_steps=300, step_interval=1.0)
    assert run.initial_conditions is None
    assert "39:13:00n" in run.scenario_path.read_text(encoding="utf-8")
    assert not (run.directory / "initial_conditions.json").exists()


def test_run_manager_rejects_unknown_profile(tmp_path: Path) -> None:
    with pytest.raises(ValueError):
        ScenarioRunManager(PROJECT_ROOT, DUEL_TEMPLATE, tmp_path, init_profile="bogus")
