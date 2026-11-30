import math

import numpy as np
import pytest

from afsim_rl.train.rule_baseline import (
    RulePolicy,
    compact_initial_conditions,
    distinct_event_sequences,
    wilson_lower_bound,
)


def _observation() -> list[float]:
    obs = [0.0] * 36
    obs[14] = 1.0
    obs[17] = 1.0
    return obs


def test_pursuit_policy_tracks_and_fires() -> None:
    action = RulePolicy("pursuit").predict(_observation(), [1] * 15)
    assert np.array_equal(action, [2, 1, 1, 1, 1])


def test_notch_policy_turns_perpendicular_and_latches_side() -> None:
    obs = _observation()
    obs[24] = 1.0
    obs[25] = 0.2
    obs[27] = 1.0  # missile straight ahead
    obs[28] = 1.0
    policy = RulePolicy("notch")
    first = policy.predict(obs, [1] * 15)
    assert first[0] == 4

    obs[26] = -0.1  # a small bearing change must not flip the notch side
    obs[27] = math.sqrt(1.0 - obs[26] ** 2)
    second = policy.predict(obs, [1] * 15)
    assert second[0] == 4


def test_drag_policy_turns_away_and_respects_fire_mask() -> None:
    obs = _observation()
    obs[24] = 1.0
    obs[27] = 1.0
    obs[28] = 1.0
    mask = [1] * 15
    mask[14] = 0
    action = RulePolicy("drag").predict(obs, mask)
    assert action[0] in (0, 4)
    assert action[2] == 2
    assert action[4] == 0


def test_rule_policy_holds_fire_outside_requested_envelope() -> None:
    obs = _observation()
    obs[15] = 0.2
    action = RulePolicy("pursuit", fire_range_norm=0.1).predict(obs, [1] * 15)
    assert action[4] == 0


def test_rule_policy_can_limit_salvo_to_one_missile() -> None:
    obs = _observation()
    obs[12] = 1.0
    action = RulePolicy("pursuit", max_in_flight=1).predict(obs, [1] * 15)
    assert action[4] == 0


def test_notch_policy_ignores_outbound_nearest_missile_and_uses_second_slot() -> None:
    obs = _observation()
    obs[24] = 1.0
    obs[25] = 0.02
    obs[27] = 1.0
    obs[28] = -0.5
    obs[29] = 1.0
    obs[30] = 0.10
    obs[32] = 1.0
    obs[33] = 0.5
    action = RulePolicy("notch").predict(obs, [1] * 15)
    assert action[0] == 4


def test_wilson_lower_bound_matches_design_reference() -> None:
    assert wilson_lower_bound(85, 100) == pytest.approx(0.767, abs=0.001)
    assert wilson_lower_bound(0, 20) == 0.0


def test_distinct_event_sequences_distinguishes_timestamps_and_events() -> None:
    results = [
        {"events": ["0.000|RADAR|on", "1.000|FIRE|BLUE1_aam_1->RED1"]},
        {"events": ["0.000|RADAR|on", "1.000|FIRE|BLUE1_aam_1->RED1"]},
        {"events": ["0.000|RADAR|on", "2.000|FIRE|BLUE1_aam_1->RED1"]},
        {"events": ["0.000|RADAR|on", "1.000|FIRE|RED1_aam_1->BLUE1"]},
    ]
    assert distinct_event_sequences(results) == 3


def test_compact_initial_conditions_extracts_or_returns_none() -> None:
    assert compact_initial_conditions({}) is None
    assert compact_initial_conditions({"initial_conditions": None}) is None
    info = {
        "initial_conditions": {
            "range_km": 76.294,
            "bearing_deg": 232.44,
            "blue": {"heading_deg": 213.21, "altitude_m": 6750.4, "speed_mps": 301.74},
            "red": {"heading_deg": 23.89, "altitude_m": 4526.2, "speed_mps": 281.16},
        }
    }
    assert compact_initial_conditions(info) == {
        "range_km": 76.29,
        "bearing_deg": 232.4,
        "blue_heading_deg": 213.2,
        "red_heading_deg": 23.9,
        "blue_alt_m": 6750,
        "red_alt_m": 4526,
        "blue_speed_mps": 301.7,
        "red_speed_mps": 281.2,
    }
