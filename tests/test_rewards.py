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
    # terminal +100，ammo -0.1，step -0.005；terminated 时 Φ_next=0、Φ_prev=0
    assert result.total == pytest.approx(99.895, abs=1e-6)
    assert result.terminated
    assert result.outcome == "win"


def test_crash_is_terminal_loss() -> None:
    result = AirCombatReward("BLUE1", "RED1").calculate([0.0] * 36, ["9.000|CRASHED|BLUE1"])
    assert result.total == pytest.approx(-100.005, abs=1e-6)
    assert result.terminated
    assert result.outcome == "crashed"


def test_time_up_penalty_and_outcome() -> None:
    result = AirCombatReward("BLUE1", "RED1").calculate([0.0] * 36, [], time_up=True)
    assert result.total == pytest.approx(-45.005, abs=1e-6)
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


def test_stale_target_track_loses_offensive_potential() -> None:
    fresh = [0.0] * 36
    fresh[14] = 1.0
    fresh[17] = 1.0
    stale = fresh.copy()
    stale[23] = 1.0
    assert AirCombatReward.potential(fresh) > 0.0
    assert AirCombatReward.potential(stale) == 0.0


def test_approaching_threat_reduces_potential() -> None:
    far = [0.0] * 36
    far[24] = 1.0
    far[25] = 0.25
    far[28] = 0.5
    close = far.copy()
    close[25] = 0.05
    close[28] = 1.0
    assert AirCombatReward.potential(close) < AirCombatReward.potential(far) < 0.0


def test_opening_threat_range_earns_positive_pbrs() -> None:
    reward = AirCombatReward("BLUE1", "RED1")
    close = [0.0] * 36
    close[24] = 1.0
    close[25] = 0.05
    close[28] = 1.0
    reward.calculate(close, [])

    outbound = close.copy()
    outbound[25] = 0.20
    outbound[28] = -0.5
    result = reward.calculate(outbound, [])
    assert result.components["shaping"] > 0.0


def test_defeating_threat_earns_positive_pbrs_even_without_target_track() -> None:
    reward = AirCombatReward("BLUE1", "RED1")
    threatened = [0.0] * 36
    threatened[24] = 1.0
    threatened[25] = 0.05
    threatened[28] = 1.0
    reward.calculate(threatened, [])
    result = reward.calculate([0.0] * 36, [])
    assert result.components["shaping"] > 0.0


def test_second_inbound_threat_is_not_hidden_by_outbound_nearest_threat() -> None:
    obs = [0.0] * 36
    obs[24] = 1.0
    obs[25] = 0.02
    obs[28] = -1.0
    obs[29] = 1.0
    obs[30] = 0.05
    obs[33] = 1.0
    with_second = AirCombatReward.potential(obs)
    obs[29] = 0.0
    nearest_only = AirCombatReward.potential(obs)
    assert with_second < 0.0
    assert nearest_only == 0.0


def _lost_track_memory(age: float, range_norm: float = 0.2) -> list[float]:
    """构造丢锁但仍在 10 秒记忆窗口内的观测：track_has=0，15–23 为外推值。"""
    obs = [0.0] * 36
    obs[14] = 0.0
    obs[15] = range_norm
    obs[16] = 0.0
    obs[17] = 1.0
    obs[23] = age
    return obs


def test_lost_track_memory_potential_decays_with_age() -> None:
    fresh_memory = AirCombatReward.potential(_lost_track_memory(0.1))
    mid_memory = AirCombatReward.potential(_lost_track_memory(0.5))
    old_memory = AirCombatReward.potential(_lost_track_memory(0.9))
    assert fresh_memory > mid_memory > old_memory > 0.0


def test_recapture_after_loss_earns_positive_pbrs() -> None:
    reward = AirCombatReward("BLUE1", "RED1")
    reward.calculate(_lost_track_memory(0.8), [])
    recaptured = _lost_track_memory(0.0)
    recaptured[14] = 1.0
    result = reward.calculate(recaptured, [])
    assert result.components["shaping"] > 0.0


def test_never_tracked_observation_has_zero_potential() -> None:
    # 从未捕获过目标时 15–23 全零，不能被当成"新鲜记忆"而凭空产生进攻势能。
    assert AirCombatReward.potential([0.0] * 36) == 0.0


def test_memory_does_not_promote_track_has() -> None:
    # 记忆只作为奖励输入，奖励侧不得把它改写成真实航迹（发射合法性只由插件掩码决定）。
    obs = _lost_track_memory(0.2)
    AirCombatReward.potential(obs)
    assert obs[14] == 0.0


def test_outbound_threat_has_zero_danger() -> None:
    obs = [0.0] * 36
    obs[24] = 1.0
    obs[25] = 0.05
    obs[28] = -0.5
    assert AirCombatReward.potential(obs) == 0.0


def test_weapon_pressure_event_rewards_ownship_only() -> None:
    reward = AirCombatReward("BLUE1", "RED1")
    result = reward.calculate(
        [0.0] * 36,
        ["12.000|WEAPON_PRESSURE|BLUE1_aam_1->RED1", "12.000|WEAPON_PRESSURE|RED1_aam_1->BLUE1"],
    )
    assert result.components["pressure"] == pytest.approx(2.0, abs=1e-6)
    assert result.total == pytest.approx(1.995, abs=1e-6)


def test_missed_shot_with_pressure_is_net_positive_without_pressure_is_net_negative() -> None:
    reward_pressured = AirCombatReward("BLUE1", "RED1")
    r1 = reward_pressured.calculate([0.0] * 36, ["1.000|FIRE|BLUE1_aam_1->RED1"])
    r2 = reward_pressured.calculate([0.0] * 36, ["10.000|WEAPON_PRESSURE|BLUE1_aam_1->RED1"])
    r3 = reward_pressured.calculate([0.0] * 36, ["20.000|WEAPON_MISSED|BLUE1_aam_1->RED1"])
    net_pressured = r1.components["ammo"] + r1.components["pressure"] + r2.components["pressure"] + r3.components["ammo"]
    assert net_pressured == pytest.approx(1.8, abs=1e-6)

    reward_blind = AirCombatReward("BLUE1", "RED1")
    b1 = reward_blind.calculate([0.0] * 36, ["1.000|FIRE|BLUE1_aam_1->RED1"])
    b2 = reward_blind.calculate([0.0] * 36, ["20.000|WEAPON_MISSED|BLUE1_aam_1->RED1"])
    assert (b1.components["ammo"] + b2.components["ammo"]) == pytest.approx(-0.2, abs=1e-6)
