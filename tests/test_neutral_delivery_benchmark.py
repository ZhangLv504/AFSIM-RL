import numpy as np
import pytest

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
    DeliveryCase,
)
from tools.benchmark_neutral_delivery import (
    TWO_STOP_BEND,
    DeliveryPhaseControl,
    DeliveryProgressReward,
    PhaseAction,
    collect_rule_demonstrations,
    delivery_policy_observation,
    evaluate_policy,
    phase_delivery_action,
    rule_action,
    train_and_evaluate_ppo,
)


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


@pytest.mark.parametrize(
    ("holding", "action", "expected"),
    [
        (False, PhaseAction.MAINTAIN, DeliveryAction.CONTINUE),
        (False, PhaseAction.SWITCH, DeliveryAction.HOLD),
        (True, PhaseAction.MAINTAIN, DeliveryAction.CONTINUE),
        (True, PhaseAction.SWITCH, DeliveryAction.RESUME),
    ],
)
def test_phase_action_mapping(holding, action, expected):
    assert phase_delivery_action(action, holding) is expected


def test_policy_stop_zone_is_derived_from_the_original_position():
    scale = np.array([120, 30, 120, 1, 2], dtype=np.float32)
    for position, at_stop in ((20.03, 0), (40.06, 1), (60.08, 0)):
        observation = np.array([position, 20, 111 - position, 0, 0], dtype=np.float32)
        base = delivery_policy_observation(observation, scale, include_stop_zone=False)
        augmented = delivery_policy_observation(observation, scale, include_stop_zone=True)
        assert augmented.dtype == np.float32
        np.testing.assert_array_equal(augmented[:-1], base)
        assert augmented[-1] == at_stop


@requires_delivery_engine
def test_phase_actions_preserve_native_afsim_trajectory(tmp_path):
    native_actions = (
        DeliveryAction.CONTINUE, DeliveryAction.CONTINUE, DeliveryAction.HOLD,
        DeliveryAction.CONTINUE, DeliveryAction.RESUME, DeliveryAction.CONTINUE,
        DeliveryAction.CONTINUE, DeliveryAction.CONTINUE,
    )
    phase_actions = [PhaseAction.SWITCH if step in (2, 4) else PhaseAction.MAINTAIN for step in range(8)]
    with (
        AfsimNeutralDeliveryEnv(run_root=tmp_path / "native") as native,
        DeliveryPhaseControl(AfsimNeutralDeliveryEnv(run_root=tmp_path / "phase")) as phase,
    ):
        native.reset(seed=42)
        phase.reset(seed=42)
        for native_action, phase_action in zip(native_actions, phase_actions, strict=True):
            native_observation, *native_result = native.step(native_action)
            phase_observation, *phase_result = phase.step(phase_action)
            np.testing.assert_array_equal(native_observation, phase_observation)
            assert native_result == phase_result
        assert phase_result[-1]["delivery_complete"]


@requires_delivery_engine
def test_rule_benchmark_runs_in_afsim(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as env:
        result = evaluate_policy(env, rule_action, [1000, 1001])
    assert result["counts"] == {"delivered": 2, "missed_stop": 0, "time_limit": 0}
    assert result["mean_steps"] == 8
    assert result["mean_reward"] == 1
    assert all(episode["stop_seconds"] == 2 for episode in result["episodes"])


@requires_delivery_engine
def test_two_stop_rule_verifies_each_station_once_even_with_extra_dwell(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path, stop_position_m=20, bend_at_m=30, second_stop_position_m=60) as env:
        delayed = False

        def rule_with_extra_dwell(observation):
            nonlocal delayed
            action = rule_action(observation, delivery_case=env.delivery_case)
            if action == DeliveryAction.RESUME and not delayed:
                delayed = True
                return DeliveryAction.CONTINUE
            return action

        episode, = evaluate_policy(env, rule_with_extra_dwell, [8000])["episodes"]

    assert episode["outcome"] == "delivered"
    assert episode["entered_second_leg"] and episode["progress_is_monotone"]
    first, second = episode["verified_stops"]
    assert [first["target_m"], second["target_m"]] == [20, 60]
    assert [first["position_m"], second["position_m"]] == pytest.approx([20, 60], abs=1)
    assert [first["stop_seconds"], second["stop_seconds"]] == [2, 2]
    assert [first["completed_at_s"], second["completed_at_s"]] == [3, 8]
    assert [first["resume_speed_mps"], second["resume_speed_mps"]] == pytest.approx([20, 20])
    assert episode["steps"] == 11


@requires_delivery_engine
@pytest.mark.parametrize(("steps_before_hold", "verified_targets"), [(1, [20]), (3, [])])
def test_two_stop_delivery_fails_if_either_stop_is_skipped(tmp_path, steps_before_hold, verified_targets):
    # Drive to exactly one station, stop for two seconds, then head to the endpoint.
    actions = iter([
        *([DeliveryAction.CONTINUE] * steps_before_hold),
        DeliveryAction.HOLD,
        DeliveryAction.CONTINUE,
        DeliveryAction.RESUME,
    ])
    with AfsimNeutralDeliveryEnv(run_root=tmp_path, stop_position_m=20, bend_at_m=30, second_stop_position_m=60) as env:
        episode, = evaluate_policy(env, lambda _: next(actions, DeliveryAction.CONTINUE), [8000])["episodes"]

    assert episode["outcome"] == "missed_stop"
    assert episode["reward"] == -1
    assert [stop["target_m"] for stop in episode["verified_stops"]] == verified_targets


def test_policy_uses_the_second_stop_zone_after_leaving_the_first():
    scale = np.array([120, 30, 120, 1, 2, 2], dtype=np.float32)
    at_second = np.array([60, 20, 51, 0, 0, 1], dtype=np.float32)
    skipped_first = at_second.copy()
    skipped_first[-1] = 0
    assert delivery_policy_observation(at_second, scale, True, delivery_case=TWO_STOP_BEND)[-1] == 1
    assert delivery_policy_observation(skipped_first, scale, True, delivery_case=TWO_STOP_BEND)[-1] == 0


@requires_delivery_engine
@pytest.mark.parametrize(
    ("policy_actions", "expected"),
    [
        ("native", [0, 0, 1, 0, 2, 0, 0, 0]),
        ("phase", [0, 0, 1, 0, 1, 0, 0, 0]),
    ],
)
def test_demonstrations_capture_pre_action_states_and_labels(tmp_path, policy_actions, expected):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as env:
        observations, actions = collect_rule_demonstrations(env, [1020], policy_actions)
    assert observations.shape == (8, 5)
    np.testing.assert_array_equal(actions, expected)
    assert observations[2][3] == 0
    assert observations[4][3] == 1
    assert observations[4][4] == 2
    assert observations[5][3] == 0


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


@requires_delivery_engine
def test_departure_credit_requires_leaving_after_a_valid_stop(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as raw_env:
        env = DeliveryProgressReward(raw_env, credit_departure=True)
        env.reset(seed=42)
        env.step(DeliveryAction.CONTINUE)
        env.step(DeliveryAction.CONTINUE)
        _, reward, *_ = env.step(DeliveryAction.HOLD)
        assert reward == pytest.approx(0.105)
        _, reward, *_ = env.step(DeliveryAction.CONTINUE)
        assert reward == pytest.approx(0.105)
        held, reward, *_ = env.step(DeliveryAction.CONTINUE)
        assert reward == pytest.approx(-0.02)
        departed, reward, *_ = env.step(DeliveryAction.RESUME)
        assert reward == pytest.approx(0.25 + 0.002 * float(departed[0] - held[0]) - 0.02)
        moved, reward, *_ = env.step(DeliveryAction.CONTINUE)
        assert reward == pytest.approx(0.002 * float(moved[0] - departed[0]) - 0.02)


@requires_delivery_engine
def test_departure_credit_uses_the_current_episode_stop(tmp_path):
    with AfsimNeutralDeliveryEnv(run_root=tmp_path) as raw_env:
        env = DeliveryProgressReward(raw_env, credit_departure=True)
        env.reset(seed=42, options={"delivery_case": DeliveryCase(80, 20)})
        env.step(DeliveryAction.CONTINUE)
        env.step(DeliveryAction.HOLD)
        held, *_ = env.step(DeliveryAction.CONTINUE)
        departed, reward, *_ = env.step(DeliveryAction.RESUME)
        assert reward == pytest.approx(0.25 + 0.002 * float(departed[0] - held[0]) - 0.02)


@requires_delivery_engine
def test_parallel_ppo_keeps_the_rollout_batch_size_and_reloads(tmp_path):
    pytest.importorskip("stable_baselines3")

    def make_env(label):
        return AfsimNeutralDeliveryEnv(run_root=tmp_path / label)

    report = train_and_evaluate_ppo(
        make_env,
        tmp_path,
        train_seed=42,
        eval_seeds=[1000, 1001],
        steps=128,
        training_reward="departure",
        policy_actions="phase",
        include_stop_zone=True,
        imitation_episodes=2,
        ppo_learning_rate=0.00003,
        workers=4,
    )
    assert report["rollout_steps_per_worker"] == 32
    assert report["rollout_batch_size"] == report["trained_steps"] == 128
    assert report["completed_rollouts"] == 1
    assert report["timings"]["learn_seconds"] >= report["timings"]["rollout_seconds"] > 0
    assert report["after_training"]["counts"]["delivered"] == 2
    assert all((tmp_path / f"ppo-training/worker-{worker}").is_dir() for worker in range(4))
