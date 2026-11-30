import math

import pytest

from afsim_rl.rewards import AirCombatReward


def test_nonterminal_tracking_reward() -> None:
    obs = [0.0] * 36
    obs[14] = 1.0
    result = AirCombatReward("BLUE1", "RED1").calculate(obs, [])
    # Φ = 2.5*1.0 + 1.5*1.0 + 1.0*(-0.5) = 3.5；首步 shaping = 0.99*3.5；step = -0.005
    assert result.total == pytest.approx(3.46, abs=1e-6)
    assert not result.terminated


def test_win_and_ammo_cost_are_attributed() -> None:
    result = AirCombatReward("BLUE1", "RED1").calculate(
        [0.0] * 36,
        ["3.000|FIRE|BLUE1_probe_weapon_1->RED1", "4.000|KILL|RED1"],
    )
    # terminal +100，ammo -0.5，step -0.005；terminated 时 Φ_next=0、Φ_prev=0
    assert result.total == pytest.approx(99.495, abs=1e-6)
    assert result.terminated
    assert result.outcome == "win"


def test_crash_is_terminal_loss() -> None:
    result = AirCombatReward("BLUE1", "RED1").calculate([0.0] * 36, ["9.000|CRASHED|BLUE1"])
    assert result.total == pytest.approx(-100.005, abs=1e-6)
    assert result.terminated
    assert result.outcome == "crashed"


def test_time_up_penalty_and_outcome() -> None:
    result = AirCombatReward("BLUE1", "RED1").calculate([0.0] * 36, [], time_up=True)
    assert result.total == pytest.approx(-15.005, abs=1e-6)
    assert not result.terminated
    assert result.outcome == "time_up"


def test_shaping_terminates_when_no_track() -> None:
    reward = AirCombatReward("BLUE1", "RED1")
    tracked = [0.0] * 36
    tracked[14] = 1.0
    reward.calculate(tracked, [])
    # 丢锁后 Φ_next=0，shaping = -Φ_prev
    result = reward.calculate([0.0] * 36, [])
    assert result.components["shaping"] == pytest.approx(-3.5, abs=1e-6)


def test_potential_bounded() -> None:
    obs = [0.0] * 36
    obs[14] = 1.0
    obs[15] = 0.0
    obs[16] = 0.0
    obs[17] = 1.0
    obs[2] = 1.0
    obs[3] = 1.0
    phi = AirCombatReward.potential(obs)
    assert -5.0 <= phi <= 5.0
    assert phi > 0.0
    assert math.isfinite(phi)
