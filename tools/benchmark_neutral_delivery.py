"""Evaluate the observation-driven rule and optionally train PPO on the fixed delivery route."""

from __future__ import annotations

import argparse
import json
from collections.abc import Callable, Sequence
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


def rule_action(observation: np.ndarray) -> DeliveryAction:
    position, _, _, holding, stop_seconds = observation
    in_stop_zone = abs(position - STOP_POSITION_M) <= STOP_TOLERANCE_M
    stop_complete = stop_seconds >= REQUIRED_STOP_SECONDS
    if holding and (stop_complete or not in_stop_zone):
        return DeliveryAction.RESUME
    if in_stop_zone and not stop_complete and not holding:
        return DeliveryAction.HOLD
    return DeliveryAction.CONTINUE


class DeliveryProgressReward(gym.Wrapper):
    """Add step feedback during training while keeping evaluation rewards unchanged."""

    def reset(self, **kwargs):
        observation, info = self.env.reset(**kwargs)
        self._previous = observation
        return observation, info

    def step(self, action):
        observation, reward, terminated, truncated, info = self.env.step(action)
        distance = float(observation[0] - self._previous[0])
        dwell = float(observation[-1] - self._previous[-1])
        self._previous = observation
        return observation, reward + 0.002 * distance + 0.25 * dwell - 0.02, terminated, truncated, info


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
) -> dict:
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.monitor import Monitor

    torch.set_num_threads(1)
    with make_env("ppo-training") as raw_training_env:
        scale = raw_training_env.observation_space.high

        def normalized(observation: np.ndarray) -> np.ndarray:
            return observation / scale

        normalized_space = gym.spaces.Box(0.0, 1.0, shape=scale.shape, dtype=np.float32)
        reward_env = DeliveryProgressReward(raw_training_env) if training_reward == "progress" else raw_training_env
        normalized_env = gym.wrappers.TransformObservation(reward_env, normalized, normalized_space)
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
                return int(action.item())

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
        "trained_steps": trained_steps,
        "recent_stochastic_training": recent_training,
        "network_input_scale": scale.tolist(),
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
    parser.add_argument("--training-reward", choices=("terminal", "progress"), default="terminal")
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
    }
    summary_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"Rule: {rule['counts']}", flush=True)
    print(f"summary={summary_path}", flush=True)

    if rule_passed and args.ppo_steps:
        try:
            report["ppo"] = train_and_evaluate_ppo(
                make_env, report_dir, args.train_seed, eval_seeds, args.ppo_steps, args.training_reward
            )
        except Exception as error:
            report["ppo_error"] = str(error)
            raise
        finally:
            summary_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0 if rule_passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
