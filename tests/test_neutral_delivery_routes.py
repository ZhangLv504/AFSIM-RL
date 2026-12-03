import pytest

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    SCENARIO,
    AfsimNeutralDeliveryEnv,
    render_delivery_route,
)
from tools.benchmark_neutral_delivery import evaluate_policy, rule_action
from tools.evaluate_neutral_delivery_routes import LENGTH_TOLERANCE_M


@pytest.mark.parametrize("length_m", [40, 120, float("nan")])
def test_route_length_requires_space_for_the_stop_and_fits_observation_range(length_m):
    with pytest.raises(ValueError, match="route length"):
        render_delivery_route(length_m)


def test_route_render_only_moves_the_end_waypoint():
    original = SCENARIO.read_text(encoding="utf-8").splitlines()
    changed = render_delivery_route(95).splitlines()
    deltas = [(before, after) for before, after in zip(original, changed, strict=True) if before != after]
    assert len(deltas) == 1
    before, after = deltas[0]
    assert before == "      position 39.001000n 1.000000e speed 20 m/s"
    assert after.startswith("      position 39.000")
    assert after.endswith("n 1.000000e speed 20 m/s")


@pytest.mark.skipif(
    not (DEFAULT_MISSION.is_file() and (DEFAULT_PLUGIN_DIR / "wsf_neutral_delivery.dll").is_file()),
    reason="AFSIM SDK mission and the neutral delivery Release plugin are required",
)
@pytest.mark.parametrize("length_m", [80.0, 95.0, 118.0])
def test_unseen_route_length_and_rule_delivery_in_afsim(tmp_path, length_m):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path, route_length_m=length_m) as env:
        result = evaluate_policy(env, rule_action, [2000])
    episode, = result["episodes"]
    assert episode["route_length_m"] == pytest.approx(length_m, abs=LENGTH_TOLERANCE_M)
    assert episode["stop_seconds"] == 2
    assert episode["outcome"] == "delivered"
