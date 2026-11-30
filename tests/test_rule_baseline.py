import math

import numpy as np
import pytest

from afsim_rl.train.rule_baseline import RulePolicy, wilson_lower_bound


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
