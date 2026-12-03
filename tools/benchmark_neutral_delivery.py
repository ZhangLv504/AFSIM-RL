"""Evaluate the observation-driven rule and optionally train PPO on the fixed delivery route."""

from __future__ import annotations

import argparse
import json
from collections.abc import Callable, Sequence
from enum import IntEnum
from pathlib import Path
from statistics import mean
from tempfile import mkdtemp

import gymnasium as gym
import numpy as np

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    PROJECT_ROOT,
    REQUIRED_STOP_SECONDS,
    STOP_POSITION_M,
    STOP_TOLERANCE_M,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
)

Policy = Callable[[np.ndarray], int]
PPO_ROLLOUT_STEPS = 128
HOLDING_INDEX = AfsimNeutralDeliveryEnv.observation_fields.index("holding")
POSITION_INDEX = AfsimNeutralDeliveryEnv.observation_fields.index("position_m")
STOP_SECONDS_INDEX = AfsimNeutralDeliveryEnv.observation_fields.index("stop_seconds")


class PhaseAction(IntEnum):
    MAINTAIN = 0
    SWITCH = 1


def phase_delivery_action(action: int, holding: bool) -> DeliveryAction:
    if PhaseAction(action) == PhaseAction.MAINTAIN:
        return DeliveryAction.CONTINUE
    return DeliveryAction.RESUME if holding else DeliveryAction.HOLD


class DeliveryPhaseControl(gym.Wrapper):
    """Expose two distinct actions in both motion phases."""

    def __init__(self, env: gym.Env):
        super().__init__(env)
        self.action_space = gym.spaces.Discrete(len(PhaseAction))
        self._holding: bool | None = None

    def reset(self, **kwargs):
        self._holding = None
        observation, info = self.env.reset(**kwargs)
        self._holding = bool(observation[HOLDING_INDEX])
        return observation, info

    def step(self, action):
        if self._holding is None:
            raise gym.error.ResetNeeded("Call reset() before applying a phase action")
        result = self.env.step(phase_delivery_action(action, self._holding))
        observation, _, terminated, truncated, _ = result
        self._holding = None if terminated or truncated else bool(observation[HOLDING_INDEX])
        return result


def is_in_stop_zone(position: float) -> bool:
    return abs(position - STOP_POSITION_M) <= STOP_TOLERANCE_M


def delivery_policy_observation(observation: np.ndarray, scale: np.ndarray, include_stop_zone: bool) -> np.ndarray:
    normalized = observation / scale
    if include_stop_zone:
        at_stop = np.float32(is_in_stop_zone(float(observation[POSITION_INDEX])))
        return np.append(normalized, at_stop)
    return normalized


def rule_action(observation: np.ndarray) -> DeliveryAction:
    position, _, _, holding, stop_seconds = observation
    in_stop_zone = is_in_stop_zone(float(position))
    stop_complete = stop_seconds >= REQUIRED_STOP_SECONDS
    if holding and (stop_complete or not in_stop_zone):
        return DeliveryAction.RESUME
    if in_stop_zone and not stop_complete and not holding:
        return DeliveryAction.HOLD
    return DeliveryAction.CONTINUE


class DeliveryProgressReward(gym.Wrapper):
    """Add step feedback during training while keeping evaluation rewards unchanged."""

    def __init__(self, env: gym.Env, *, credit_departure: bool = False):
        super().__init__(env)
        self._credit_departure = credit_departure

    def stop_credit(self, observation: np.ndarray) -> float:
        dwell = float(observation[STOP_SECONDS_INDEX])
        if not self._credit_departure:
            return 0.25 * dwell

        # The second half of the credit is earned only once the vehicle leaves the stop.
        departed = (
            dwell >= REQUIRED_STOP_SECONDS
            and observation[POSITION_INDEX] > STOP_POSITION_M + STOP_TOLERANCE_M
        )
        return 0.125 * dwell + (0.25 if departed else 0.0)

    def reset(self, **kwargs):
        observation, info = self.env.reset(**kwargs)
        self._previous = observation
        return observation, info

    def step(self, action):
        observation, reward, terminated, truncated, info = self.env.step(action)
        distance = float(observation[POSITION_INDEX] - self._previous[POSITION_INDEX])
        stop_progress = self.stop_credit(observation) - self.stop_credit(self._previous)
        self._previous = observation
        return observation, reward + 0.002 * distance + stop_progress - 0.02, terminated, truncated, info


def evaluate_policy(env: AfsimNeutralDeliveryEnv, policy: Policy, seeds: Sequence[int]) -> dict:
    episodes = []
    for seed in seeds:
        observation, _ = env.reset(seed=seed)
        assert env.last_run is not None
        actions = []
        episode_reward = 0.0
        while True:
            action = DeliveryAction(policy(observation))
            actions.append(action.name)
            observation, reward, terminated, truncated, info = env.step(action)
            episode_reward += reward
            if terminated or truncated:
                break
        if truncated:
            outcome = "time_limit"
        else:
            outcome = "delivered" if info["delivery_complete"] else "missed_stop"
        episodes.append(
            {
                "seed": seed,
                "engine_seed": info["engine_seed"],
                "outcome": outcome,
                "reward": episode_reward,
                "steps": len(actions),
                "stop_seconds": int(observation[-1]),
                "actions": actions,
                "run_directory": str(env.last_run.directory),
            }
        )

    counts = {
        outcome: sum(episode["outcome"] == outcome for episode in episodes)
        for outcome in ("delivered", "missed_stop", "time_limit")
    }
    return {
        "counts": counts,
        "success_rate": counts["delivered"] / len(episodes),
        "mean_steps": mean(episode["steps"] for episode in episodes),
        "mean_reward": mean(episode["reward"] for episode in episodes),
        "episodes": episodes,
    }


def train_and_evaluate_ppo(
    make_env: Callable[[str], AfsimNeutralDeliveryEnv],
    output_dir: Path,
    train_seed: int,
    eval_seeds: Sequence[int],
    steps: int,
    training_reward: str,
    policy_actions: str = "native",
    include_stop_zone: bool = False,
) -> dict:
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.monitor import Monitor

    torch.set_num_threads(1)
    with make_env("ppo-training") as raw_training_env:
        scale = raw_training_env.observation_space.high

        def normalized(observation: np.ndarray) -> np.ndarray:
            return delivery_policy_observation(observation, scale, include_stop_zone)

        observation_fields = raw_training_env.observation_fields
        if include_stop_zone:
            observation_fields = (*observation_fields, "in_stop_zone")
        normalized_space = gym.spaces.Box(0.0, 1.0, shape=(len(observation_fields),), dtype=np.float32)
        reward_env = raw_training_env
        if training_reward != "terminal":
            reward_env = DeliveryProgressReward(raw_training_env, credit_departure=training_reward == "departure")
        action_env = DeliveryPhaseControl(reward_env) if policy_actions == "phase" else reward_env
        normalized_env = gym.wrappers.TransformObservation(action_env, normalized, normalized_space)
        training_env = Monitor(normalized_env, info_keywords=("delivery_complete",))
        model = PPO(
            "MlpPolicy",
            training_env,
            seed=train_seed,
            device="cpu",
            n_steps=PPO_ROLLOUT_STEPS,
            batch_size=64,
        )

        def evaluate_model(policy_model: PPO, label: str) -> dict:
            def ppo_action(observation: np.ndarray) -> int:
                action, _ = policy_model.predict(normalized(observation), deterministic=True)
                index = int(action.item())
                if policy_actions == "phase":
                    return phase_delivery_action(index, bool(observation[HOLDING_INDEX]))
                return index

            with make_env(label) as env:
                return evaluate_policy(env, ppo_action, eval_seeds)

        before_training = evaluate_model(model, "ppo-before-training")
        print(f"PPO before training: {before_training['counts']}", flush=True)
        print(f"Training PPO for {steps} steps", flush=True)
        model.learn(total_timesteps=steps)
        model_path = output_dir / "ppo.zip"
        model.save(model_path)
        trained_steps = model.num_timesteps
        recent_episodes = model.ep_info_buffer
        recent_training = {
            "episodes": len(recent_episodes),
            "delivered": sum(episode["delivery_complete"] for episode in recent_episodes),
        }

    evaluation = evaluate_model(PPO.load(model_path, device="cpu"), "ppo-after-training")
    print(f"PPO after training: {evaluation['counts']}", flush=True)
    return {
        "training_seed": train_seed,
        "training_reward": training_reward,
        "policy_actions": policy_actions,
        "trained_steps": trained_steps,
        "recent_stochastic_training": recent_training,
        "network_input_scale": scale.tolist(),
        "network_input_fields": observation_fields,
        "model": str(model_path),
        "before_training": before_training,
        "after_training": evaluation,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, default=DEFAULT_MISSION)
    parser.add_argument("--plugin-dir", type=Path, default=DEFAULT_PLUGIN_DIR)
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--eval-seed", type=int, default=1000)
    parser.add_argument("--train-seed", type=int, default=42)
    parser.add_argument("--ppo-steps", type=int, default=0, help="Train if nonzero. Use a multiple of 128.")
    parser.add_argument("--training-reward", choices=("terminal", "progress", "departure"), default="terminal")
    parser.add_argument("--policy-actions", choices=("native", "phase"), default="native")
    parser.add_argument("--include-stop-zone", action="store_true", help="Add a stop-zone indicator to PPO observations.")
    parser.add_argument("--out-dir", type=Path, default=PROJECT_ROOT / "workspace" / "neutral_delivery" / "benchmark")
    args = parser.parse_args()
    if args.episodes < 1 or args.eval_seed < 0:
        parser.error("episodes must be positive and eval-seed must be nonnegative")
    if not 0 <= args.train_seed < 2**32:
        parser.error("train-seed must be an unsigned 32-bit integer")
    if args.ppo_steps < 0 or args.ppo_steps % PPO_ROLLOUT_STEPS:
        parser.error("ppo-steps must be a nonnegative multiple of 128")

    args.out_dir.mkdir(parents=True, exist_ok=True)
    report_dir = Path(mkdtemp(prefix="run-", dir=args.out_dir.resolve()))
    summary_path = report_dir / "summary.json"
    eval_seeds = list(range(args.eval_seed, args.eval_seed + args.episodes))

    def make_env(label: str) -> AfsimNeutralDeliveryEnv:
        return AfsimNeutralDeliveryEnv(mission=args.mission, plugin_dir=args.plugin_dir, run_root=report_dir / label)

    with make_env("rule") as env:
        rule = evaluate_policy(env, rule_action, eval_seeds)
    rule_passed = rule["counts"]["delivered"] == args.episodes
    report = {
        "rule_passed": rule_passed,
        "scenario": "fixed_delivery_route",
        "evaluation_seeds": eval_seeds,
        "rule": rule,
        "ppo_requested_steps": args.ppo_steps,
        "ppo_requested_training_reward": args.training_reward,
        "ppo_requested_policy_actions": args.policy_actions,
        "ppo_requested_stop_zone": args.include_stop_zone,
    }
    summary_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"Rule: {rule['counts']}", flush=True)
    print(f"summary={summary_path}", flush=True)

    if rule_passed and args.ppo_steps:
        try:
            report["ppo"] = train_and_evaluate_ppo(
                make_env, report_dir, args.train_seed, eval_seeds,
                steps=args.ppo_steps,
                training_reward=args.training_reward,
                policy_actions=args.policy_actions,
                include_stop_zone=args.include_stop_zone,
            )
        except Exception as error:
            report["ppo_error"] = str(error)
            raise
        finally:
            summary_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0 if rule_passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
