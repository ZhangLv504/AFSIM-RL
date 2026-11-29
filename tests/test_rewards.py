from afsim_rl.rewards import AirCombatReward


def test_nonterminal_tracking_reward() -> None:
    obs = [0.0] * 36
    obs[14] = 1.0
    result = AirCombatReward("BLUE1", "RED1").calculate(obs, [])
    assert result.total == 0.04
    assert not result.terminated


def test_win_and_ammo_cost_are_attributed() -> None:
    result = AirCombatReward("BLUE1", "RED1").calculate(
        [0.0] * 36,
        ["3.000|FIRE|BLUE1_probe_weapon_1->RED1", "4.000|KILL|RED1"],
    )
    assert result.total == 99.79
    assert result.terminated
    assert result.outcome == "win"


def test_crash_is_terminal_loss() -> None:
    result = AirCombatReward("BLUE1", "RED1").calculate([0.0] * 36, ["9.000|CRASHED|BLUE1"])
    assert result.total == -100.01
    assert result.terminated
    assert result.outcome == "crashed"
