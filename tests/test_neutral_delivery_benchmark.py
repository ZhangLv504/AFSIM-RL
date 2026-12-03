import numpy as np
import pytest

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
)
from tools.benchmark_neutral_delivery import DeliveryProgressReward, evaluate_policy, rule_action


requires_delivery_engine = pytest.mark.skipif(
    not (DEFAULT_MISSION.is_file() and (DEFAULT_PLUGIN_DIR / "wsf_neutral_delivery.dll").is_file()),
    reason="AFSIM SDK mission and the neutral delivery Release plugin are required",
)


@pytest.mark.parametrize(
    ("position", "holding", "stop_seconds", "expected_action"),
    [
        (0, 0, 0, DeliveryAction.CONTINUE),
        (38, 0, 0, DeliveryAction.CONTINUE),
        (39, 0, 0, DeliveryAction.HOLD),
        (41, 0, 0, DeliveryAction.HOLD),
        (40, 1, 1, DeliveryAction.CONTINUE),
        (40, 1, 2, DeliveryAction.RESUME),
        (40, 0, 2, DeliveryAction.CONTINUE),
        (20, 1, 0, DeliveryAction.RESUME),
    ],
)
def test_rule_uses_observed_stop_zone_and_dwell(position, holding, stop_seconds, expected_action):
    observation = np.array([position, 0, 80, holding, stop_seconds], dtype=np.float32)
    assert rule_action(observation) is expected_action


@requires_delivery_engine
def test_rule_benchmark_runs_in_afsim(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as env:
        result = evaluate_policy(env, rule_action, [1000, 1001])
    assert result["counts"] == {"delivered": 2, "missed_stop": 0, "time_limit": 0}
    assert result["mean_steps"] == 8
    assert result["mean_reward"] == 1
    assert all(episode["stop_seconds"] == 2 for episode in result["episodes"])


@requires_delivery_engine
def test_training_feedback_distinguishes_progress_and_valid_stop(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as raw_env:
        env = DeliveryProgressReward(raw_env)
        env.reset(seed=42)
        _, reward, *_ = env.step(DeliveryAction.HOLD)
        assert reward == pytest.approx(-0.02)
        env.reset(seed=42)
        _, reward, *_ = env.step(DeliveryAction.CONTINUE)
        assert 0 < reward < 0.03
        env.step(DeliveryAction.CONTINUE)
        _, reward, *_ = env.step(DeliveryAction.HOLD)
        assert reward == pytest.approx(0.23)
        _, reward, *_ = env.step(DeliveryAction.CONTINUE)
        assert reward == pytest.approx(0.23)
