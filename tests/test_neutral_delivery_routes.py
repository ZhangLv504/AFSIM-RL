from functools import partial
from pathlib import Path

import numpy as np
import pytest

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    DEFAULT_ROUTE_LENGTH_M,
    SCENARIO,
    AfsimNeutralDeliveryEnv,
    DeliveryCase,
    render_delivery_route,
)
from tools.benchmark_neutral_delivery import DeliveryCaseSchedule, delivery_policy_observation, evaluate_policy, rule_action
from tools.evaluate_neutral_delivery_routes import LENGTH_TOLERANCE_M, matches_stop_trace, same_delivery_case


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


def test_route_render_changes_both_waypoint_speeds():
    original = SCENARIO.read_text(encoding="utf-8")
    changed = render_delivery_route(None, cruise_speed_mps=10)
    assert changed.count(" speed 10 m/s") == 2
    assert changed.replace(" speed 10 m/s", " speed 20 m/s") == original


def test_route_render_adds_a_north_to_east_bend():
    changed = render_delivery_route(None, bend_at_m=30)
    waypoints = [line.split() for line in changed.splitlines() if line.strip().startswith("position ")]
    assert len(waypoints) == 3
    assert waypoints[0][2] == waypoints[1][2]
    assert waypoints[1][1] == waypoints[2][1]
    assert float(waypoints[1][1][:-1]) > float(waypoints[0][1][:-1])
    assert float(waypoints[2][2][:-1]) > float(waypoints[1][2][:-1])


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


def test_frozen_policy_stop_zone_uses_the_case_target():
    observation = np.array([20.03, 20, 91.09, 0, 0], dtype=np.float32)
    scale = np.array([120, 30, 120, 1, 2], dtype=np.float32)
    original = delivery_policy_observation(observation, scale, True)
    relocated = delivery_policy_observation(observation, scale, True, stop_position_m=20)
    np.testing.assert_array_equal(original[:-1], relocated[:-1])
    assert original[-1] == 0
    assert relocated[-1] == 1


def test_holdout_identity_uses_route_stop_and_speed():
    training = DeliveryCase(80, 20)
    assert same_delivery_case(training, DeliveryCase(80.01, 20))
    assert not same_delivery_case(training, DeliveryCase(80, 60))
    assert not same_delivery_case(training, DeliveryCase(95, 20))
    assert not same_delivery_case(training, DeliveryCase(80, 20, 10))
    assert not same_delivery_case(training, DeliveryCase(80, 20, bend_at_m=30))
    assert not same_delivery_case(training, DeliveryCase(80, 20, second_stop_position_m=60))
    assert same_delivery_case(DeliveryCase(), DeliveryCase(DEFAULT_ROUTE_LENGTH_M, 40))


def test_two_stop_trace_checks_order_and_requires_both_stops_for_delivery():
    targets = (20, 80)
    first = {"target_m": 20, "position_m": 20.03, "stop_seconds": 2, "completed_at_s": 3}
    second = {"target_m": 80, "position_m": 79.94, "stop_seconds": 2, "completed_at_s": 8}
    episode = {"target_stop_positions_m": targets, "outcome": "delivered", "verified_stops": [first, second]}
    assert matches_stop_trace(episode, targets)
    assert not matches_stop_trace({**episode, "verified_stops": [first]}, targets)
    assert not matches_stop_trace({**episode, "verified_stops": [second, first]}, targets)
    assert not matches_stop_trace({**episode, "verified_stops": [first, {**second, "stop_seconds": 1}]}, targets)
    assert matches_stop_trace({**episode, "outcome": "missed_stop", "verified_stops": [first]}, targets)


@pytest.mark.skipif(
    not (DEFAULT_MISSION.is_file() and (DEFAULT_PLUGIN_DIR / "wsf_neutral_delivery.dll").is_file()),
    reason="AFSIM SDK mission and the neutral delivery Release plugin are required",
)
def test_case_schedule_rotates_and_restarts_at_the_worker_offset(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as raw:
        cases = [DeliveryCase(80, 20), DeliveryCase(95, 60)]
        env = DeliveryCaseSchedule(raw, cases, worker=1)
        for seed, index in [(42, 1), (None, 0), (42, 1)]:
            observation, info = env.reset(seed=seed)
            assert info["delivery_case_index"] == index
            assert observation[2] == pytest.approx(cases[index].route_length_m, abs=LENGTH_TOLERANCE_M)
            assert raw.stop_position_m == cases[index].stop_position_m
            assert observation[4] == 0


@pytest.mark.skipif(
    not (DEFAULT_MISSION.is_file() and (DEFAULT_PLUGIN_DIR / "wsf_neutral_delivery.dll").is_file()),
    reason="AFSIM SDK mission and the neutral delivery Release plugin are required",
)
@pytest.mark.parametrize("stop_position_m", [20.0, 60.0])
def test_unseen_stop_position_and_rule_delivery_in_afsim(tmp_path, stop_position_m):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path, stop_position_m=stop_position_m) as env:
        result = evaluate_policy(env, partial(rule_action, stop_position_m=stop_position_m), [3000])
    episode, = result["episodes"]
    assert episode["route_length_m"] == pytest.approx(DEFAULT_ROUTE_LENGTH_M, abs=LENGTH_TOLERANCE_M)
    assert episode["target_stop_position_m"] == stop_position_m
    assert episode["verified_stop_position_m"] == pytest.approx(stop_position_m, abs=1)
    assert episode["stop_seconds"] == 2
    assert episode["outcome"] == "delivered"


@pytest.mark.skipif(
    not (DEFAULT_MISSION.is_file() and (DEFAULT_PLUGIN_DIR / "wsf_neutral_delivery.dll").is_file()),
    reason="AFSIM SDK mission and the neutral delivery Release plugin are required",
)
def test_unseen_cruise_speed_is_restored_after_stop_in_afsim(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path, cruise_speed_mps=10) as env:
        result = evaluate_policy(env, rule_action, [6000])
    episode, = result["episodes"]
    assert episode["route_length_m"] == pytest.approx(DEFAULT_ROUTE_LENGTH_M, abs=LENGTH_TOLERANCE_M)
    assert episode["initial_speed_mps"] == pytest.approx(10)
    assert episode["first_resume_speed_mps"] == pytest.approx(10)
    assert episode["verified_stop_position_m"] == pytest.approx(40, abs=1)
    assert episode["steps"] == 14
    assert episode["outcome"] == "delivered"


@pytest.mark.skipif(
    not (DEFAULT_MISSION.is_file() and (DEFAULT_PLUGIN_DIR / "wsf_neutral_delivery.dll").is_file()),
    reason="AFSIM SDK mission and the neutral delivery Release plugin are required",
)
def test_rule_drives_the_bend_then_stops_and_resumes_in_afsim(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path, bend_at_m=30) as env:
        result = evaluate_policy(env, rule_action, [7000])
    episode, = result["episodes"]
    assert episode["route_length_m"] == pytest.approx(DEFAULT_ROUTE_LENGTH_M, abs=LENGTH_TOLERANCE_M)
    assert episode["outcome"] == "delivered"
    assert episode["verified_stop_position_m"] == pytest.approx(40, abs=1)
    assert episode["first_resume_speed_mps"] == pytest.approx(20)
    assert episode["entered_second_leg"] is True
    assert episode["progress_is_monotone"]

    stdout = Path(episode["run_directory"], "mission.stdout.log").read_text(encoding="utf-8")
    path_frames = [line.split() for line in stdout.splitlines() if line.startswith("NEUTRAL_DELIVERY_PATH ")]
    progress = [
        float(line.split()[3]) for line in stdout.splitlines() if line.startswith("NEUTRAL_DELIVERY state ")
    ]
    assert len(path_frames) == len(progress) == episode["steps"] + 1
    assert all(delta >= -0.01 for delta in np.diff(progress))
    assert {int(frame[2]) for frame in path_frames} == {1, 2}
    second_leg = next(frame for frame in path_frames if frame[2] == "2")
    assert float(second_leg[3]) > float(path_frames[0][3])
    assert float(second_leg[4]) > float(path_frames[0][4])
