"""Benchmark the fixed delivery route with rule control and optional imitation and PPO training."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import time
from collections.abc import Callable, Sequence
from contextlib import ExitStack
from dataclasses import asdict
from enum import IntEnum
from functools import partial
from pathlib import Path
from statistics import mean
from tempfile import mkdtemp
from typing import TYPE_CHECKING

import gymnasium as gym
import numpy as np

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    PROJECT_ROOT,
    REQUIRED_STOP_SECONDS,
    STATIONARY_TOLERANCE,
    STOP_POSITION_M,
    STOP_TOLERANCE_M,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
    DeliveryCase,
)

if TYPE_CHECKING:
    from stable_baselines3 import PPO
    from stable_baselines3.common.policies import ActorCriticPolicy

Policy = Callable[[np.ndarray], int]
PPO_ROLLOUT_STEPS = 128
IMITATION_EPOCHS = 256
IMITATION_LEARNING_RATE = 0.003
HOLDING_INDEX = AfsimNeutralDeliveryEnv.observation_fields.index("holding")
POSITION_INDEX = AfsimNeutralDeliveryEnv.observation_fields.index("position_m")
SPEED_INDEX = AfsimNeutralDeliveryEnv.observation_fields.index("speed_mps")
REMAINING_INDEX = AfsimNeutralDeliveryEnv.observation_fields.index("remaining_m")
STOP_SECONDS_INDEX = AfsimNeutralDeliveryEnv.observation_fields.index("stop_seconds")
STOPS_COMPLETED_INDEX = len(AfsimNeutralDeliveryEnv.observation_fields)
TWO_STOP_BEND = DeliveryCase(stop_position_m=20, bend_at_m=30, second_stop_position_m=60)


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


class DeliveryCaseSchedule(gym.Wrapper):
    """Rotate tasks per episode, starting at a different offset for each worker."""

    def __init__(self, env: gym.Env, cases: Sequence[DeliveryCase], worker: int):
        super().__init__(env)
        self._cases = tuple(cases)
        if not self._cases:
            raise ValueError("At least one delivery case is required")
        self._first_index = worker % len(self._cases)
        self._next_index = self._first_index

    def reset(self, *, seed=None, options=None):
        index = self._first_index if seed is not None else self._next_index
        case_options = {**(options or {}), "delivery_case": self._cases[index]}
        observation, info = self.env.reset(seed=seed, options=case_options)
        self._active_index = index
        self._next_index = (index + 1) % len(self._cases)
        return observation, {**info, "delivery_case_index": index}

    def step(self, action):
        observation, reward, terminated, truncated, info = self.env.step(action)
        return observation, reward, terminated, truncated, {**info, "delivery_case_index": self._active_index}


def is_in_stop_zone(position: float, stop_position_m: float = STOP_POSITION_M) -> bool:
    return abs(position - stop_position_m) <= STOP_TOLERANCE_M


def active_stop_index(observation: np.ndarray) -> int:
    if len(observation) == STOPS_COMPLETED_INDEX:
        return 0
    # Keep the just-completed stop active while its verified dwell is visible.
    completed = int(observation[STOPS_COMPLETED_INDEX])
    return completed - int(observation[STOP_SECONDS_INDEX] >= REQUIRED_STOP_SECONDS)


def delivery_policy_observation(
    observation: np.ndarray,
    scale: np.ndarray,
    include_stop_zone: bool,
    *,
    stop_position_m: float = STOP_POSITION_M,
    delivery_case: DeliveryCase | None = None,
) -> np.ndarray:
    normalized = observation / scale
    if include_stop_zone:
        if delivery_case is not None:
            stop_position_m = delivery_case.stop_positions_m[active_stop_index(observation)]
        at_stop = np.float32(is_in_stop_zone(float(observation[POSITION_INDEX]), stop_position_m))
        return np.append(normalized, at_stop)
    return normalized


def deterministic_ppo_policy(
    model: PPO,
    scale: np.ndarray,
    policy_actions: str,
    include_stop_zone: bool,
    *,
    stop_position_m: float = STOP_POSITION_M,
    delivery_case: DeliveryCase | None = None,
) -> Policy:
    def predict(observation: np.ndarray) -> int:
        features = delivery_policy_observation(
            observation, scale, include_stop_zone, stop_position_m=stop_position_m, delivery_case=delivery_case
        )
        action, _ = model.predict(features, deterministic=True)
        index = int(action.item())
        if policy_actions == "phase":
            return phase_delivery_action(index, bool(observation[HOLDING_INDEX]))
        return index

    return predict


def rule_action(
    observation: np.ndarray, *, stop_position_m: float = STOP_POSITION_M, delivery_case: DeliveryCase | None = None
) -> DeliveryAction:
    if delivery_case is not None:
        stop_position_m = delivery_case.stop_positions_m[active_stop_index(observation)]
    position = observation[POSITION_INDEX]
    holding = observation[HOLDING_INDEX]
    stop_seconds = observation[STOP_SECONDS_INDEX]
    in_stop_zone = is_in_stop_zone(float(position), stop_position_m)
    stop_complete = stop_seconds >= REQUIRED_STOP_SECONDS
    if holding and (stop_complete or not in_stop_zone):
        return DeliveryAction.RESUME
    if in_stop_zone and not stop_complete and not holding:
        return DeliveryAction.HOLD
    return DeliveryAction.CONTINUE


class DeliveryProgressReward(gym.Wrapper):
    """Add step feedback during training while keeping evaluation rewards unchanged."""

    def __init__(self, env: AfsimNeutralDeliveryEnv, *, credit_departure: bool = False):
        super().__init__(env)
        self._credit_departure = credit_departure

    def stop_credit(self, observation: np.ndarray) -> float:
        dwell = float(observation[STOP_SECONDS_INDEX])
        index = active_stop_index(observation)
        if not self._credit_departure:
            return 0.5 * index + 0.25 * dwell

        # The second half of the credit is earned only once the vehicle leaves the stop.
        departed = (
            dwell >= REQUIRED_STOP_SECONDS
            and observation[POSITION_INDEX] > self.env.delivery_case.stop_positions_m[index] + STOP_TOLERANCE_M
        )
        return 0.5 * index + 0.125 * dwell + (0.25 if departed else 0.0)

    def reset(self, **kwargs):
        observation, info = self.env.reset(**kwargs)
        self._previous = observation
        self._previous_stop_credit = self.stop_credit(observation)
        return observation, info

    def step(self, action):
        observation, reward, terminated, truncated, info = self.env.step(action)
        distance = float(observation[POSITION_INDEX] - self._previous[POSITION_INDEX])
        credit = self.stop_credit(observation)
        stop_progress = credit - self._previous_stop_credit
        self._previous = observation
        self._previous_stop_credit = credit
        return observation, reward + 0.002 * distance + stop_progress - 0.02, terminated, truncated, info


def evaluate_policy(env: AfsimNeutralDeliveryEnv, policy: Policy, seeds: Sequence[int]) -> dict:
    episodes = []
    for seed in seeds:
        observation, _ = env.reset(seed=seed)
        route_length_m = float(observation[REMAINING_INDEX])
        initial_speed_mps = float(observation[SPEED_INDEX])
        previous_position = float(observation[POSITION_INDEX])
        progress_is_monotone = True
        assert env.last_run is not None
        actions = []
        episode_reward = 0.0
        first_hold_position_m = None
        verified_stops = []
        first_resume_speed_mps = None
        while True:
            action = DeliveryAction(policy(observation))
            actions.append(action.name)
            if action == DeliveryAction.HOLD and first_hold_position_m is None:
                first_hold_position_m = float(observation[POSITION_INDEX])
            resuming = action == DeliveryAction.RESUME and bool(observation[HOLDING_INDEX])
            resuming_after_stop = resuming and observation[STOP_SECONDS_INDEX] == REQUIRED_STOP_SECONDS
            observation, reward, terminated, truncated, info = env.step(action)
            episode_reward += reward
            position = float(observation[POSITION_INDEX])
            progress_is_monotone = progress_is_monotone and position >= previous_position - STATIONARY_TOLERANCE
            previous_position = position
            if resuming and first_resume_speed_mps is None:
                first_resume_speed_mps = float(observation[SPEED_INDEX])
            if resuming_after_stop:
                verified_stops[-1].setdefault("resume_speed_mps", float(observation[SPEED_INDEX]))
            if (
                observation[STOP_SECONDS_INDEX] == REQUIRED_STOP_SECONDS
                and active_stop_index(observation) == len(verified_stops)
            ):
                verified_stops.append({
                    "target_m": env.delivery_case.stop_positions_m[len(verified_stops)],
                    "position_m": position,
                    "stop_seconds": int(observation[STOP_SECONDS_INDEX]),
                    "completed_at_s": info["simulation_seconds"],
                })
            if terminated or truncated:
                break
        if truncated:
            outcome = "time_limit"
        else:
            outcome = "delivered" if info["delivery_complete"] else "missed_stop"
        entered_second_leg = None
        if env.bend_at_m is not None:
            stdout = env.last_run.stdout_path.read_text(encoding="utf-8")
            entered_second_leg = any(
                line.split()[2:3] == ["2"] for line in stdout.splitlines() if line.startswith("NEUTRAL_DELIVERY_PATH ")
            )
        episode = {
            "seed": seed,
            "engine_seed": info["engine_seed"],
            "route_length_m": route_length_m,
            "target_cruise_speed_mps": env.cruise_speed_mps,
            "initial_speed_mps": initial_speed_mps,
            "first_resume_speed_mps": first_resume_speed_mps,
            "target_bend_at_m": env.bend_at_m,
            "entered_second_leg": entered_second_leg,
            "progress_is_monotone": progress_is_monotone,
            "target_stop_position_m": env.stop_position_m,
            "first_hold_position_m": first_hold_position_m,
            "verified_stop_position_m": verified_stops[0]["position_m"] if verified_stops else None,
            "outcome": outcome,
            "reward": episode_reward,
            "steps": len(actions),
            "stop_seconds": int(observation[STOP_SECONDS_INDEX]),
            "actions": actions,
            "run_directory": str(env.last_run.directory),
        }
        if env.delivery_case.second_stop_position_m is not None:
            episode["target_stop_positions_m"] = env.delivery_case.stop_positions_m
            episode["verified_stops"] = verified_stops
        episodes.append(episode)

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


def collect_rule_demonstrations(
    env: AfsimNeutralDeliveryEnv, seeds: Sequence[int], policy_actions: str
) -> tuple[np.ndarray, np.ndarray]:
    observations = []
    labels = []

    def record_action(observation: np.ndarray) -> DeliveryAction:
        action = rule_action(observation, delivery_case=env.delivery_case)
        observations.append(observation.copy())
        if policy_actions == "phase":
            labels.append(int(action != DeliveryAction.CONTINUE))
        else:
            labels.append(int(action))
        return action

    report = evaluate_policy(env, record_action, seeds)
    if report["counts"]["delivered"] != len(seeds):
        raise RuntimeError(f"Rule demonstrations did not all succeed: {report['counts']}")
    return np.stack(observations), np.array(labels, dtype=np.int64)


def fit_rule_demonstrations(policy: ActorCriticPolicy, observations: np.ndarray, labels: np.ndarray) -> dict:
    import torch

    inputs, _ = policy.obs_to_tensor(observations)
    targets = torch.as_tensor(labels, device=policy.device)
    optimizer = torch.optim.Adam(policy.parameters(), lr=IMITATION_LEARNING_RATE)
    policy.set_training_mode(True)
    with torch.no_grad():
        initial_loss = float(-policy.get_distribution(inputs).log_prob(targets).mean())
    for _ in range(IMITATION_EPOCHS):
        loss = -policy.get_distribution(inputs).log_prob(targets).mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
    policy.set_training_mode(False)
    with torch.no_grad():
        distribution = policy.get_distribution(inputs)
        final_loss = float(-distribution.log_prob(targets).mean())
        accuracy = float((distribution.get_actions(deterministic=True) == targets).float().mean())
    return {
        "samples": len(labels),
        "epochs": IMITATION_EPOCHS,
        "learning_rate": IMITATION_LEARNING_RATE,
        "initial_loss": initial_loss,
        "final_loss": final_loss,
        "demonstration_accuracy": accuracy,
    }


def policy_weights_sha256(policy: ActorCriticPolicy) -> str:
    digest = hashlib.sha256()
    for name, tensor in sorted(policy.state_dict().items()):
        digest.update(name.encode("utf-8") + b"\0")
        digest.update(tensor.detach().cpu().contiguous().numpy().tobytes())
    return digest.hexdigest()


def initialize_from_imitation(
    model: PPO, report_path: Path, observation_fields: Sequence[str], scale: np.ndarray, policy_actions: str
) -> dict:
    from stable_baselines3 import PPO

    report_path = report_path.resolve()
    metadata = json.loads(report_path.read_text(encoding="utf-8"))["ppo"]
    if (
        not metadata.get("imitation")
        or tuple(metadata["network_input_fields"]) != tuple(observation_fields)
        or not np.array_equal(metadata["network_input_scale"], scale)
        or metadata["policy_actions"] != policy_actions
    ):
        raise ValueError(f"Imitation checkpoint configuration does not match the training environment: {report_path}")
    checkpoint = report_path.parent / "imitation.zip"
    source = PPO.load(checkpoint, device="cpu")
    if source.observation_space != model.observation_space or source.action_space != model.action_space:
        raise ValueError(f"Imitation checkpoint spaces do not match the training environment: {checkpoint}")
    model.policy.load_state_dict(source.policy.state_dict())
    with checkpoint.open("rb") as stream:
        return {"checkpoint": str(checkpoint), "sha256": hashlib.file_digest(stream, "sha256").hexdigest()}


def train_and_evaluate_ppo(
    make_env: Callable[[str], AfsimNeutralDeliveryEnv],
    output_dir: Path,
    train_seed: int,
    eval_seeds: Sequence[int],
    steps: int,
    training_reward: str,
    policy_actions: str = "native",
    include_stop_zone: bool = False,
    imitation_episodes: int = 0,
    ppo_learning_rate: float = 0.0003,
    workers: int = 1,
    initial_imitation_report: Path | None = None,
    training_cases: Sequence[DeliveryCase] = (),
) -> dict:
    if workers < 1 or PPO_ROLLOUT_STEPS % workers:
        raise ValueError("workers must be a positive divisor of the PPO rollout batch size")
    if imitation_episodes and initial_imitation_report is not None:
        raise ValueError("Choose new imitation episodes or a saved imitation checkpoint")
    if training_cases and not include_stop_zone:
        raise ValueError("Mixed delivery cases require the stop-zone policy input")

    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv

    class TrainingTelemetry(BaseCallback):
        def __init__(self):
            super().__init__()
            self.durations = []
            self.case_counts = [{"episodes": 0, "delivered": 0} for _ in training_cases]

        def _on_rollout_start(self) -> None:
            self.started = time.perf_counter()

        def _on_step(self) -> bool:
            if training_cases:
                for info in self.locals["infos"]:
                    episode = info.get("episode")
                    if episode is not None:
                        counts = self.case_counts[episode["delivery_case_index"]]
                        counts["episodes"] += 1
                        counts["delivered"] += int(episode["delivery_complete"])
            return True

        def _on_rollout_end(self) -> None:
            self.durations.append(time.perf_counter() - self.started)

    torch.set_num_threads(1)
    timings = {}
    with make_env("ppo-spec") as spec, ExitStack() as cleanup:
        scale = spec.observation_space.high
        evaluation_case = spec.delivery_case
        if any(len(case.stop_positions_m) != len(evaluation_case.stop_positions_m) for case in training_cases):
            raise ValueError("Training and evaluation cases must have the same number of stops")

        def normalized(observation: np.ndarray) -> np.ndarray:
            return delivery_policy_observation(
                observation, scale, include_stop_zone, delivery_case=evaluation_case
            )

        observation_fields = spec.observation_fields
        if include_stop_zone:
            observation_fields = (*observation_fields, "in_stop_zone")
        normalized_space = gym.spaces.Box(0.0, 1.0, shape=(len(observation_fields),), dtype=np.float32)

        def make_training_env(worker: int) -> gym.Env:
            raw = make_env(f"ppo-training/worker-{worker}")
            reward_env = raw
            if training_reward != "terminal":
                reward_env = DeliveryProgressReward(raw, credit_departure=training_reward == "departure")
            action_env = DeliveryPhaseControl(reward_env) if policy_actions == "phase" else reward_env

            def transform(observation: np.ndarray) -> np.ndarray:
                return delivery_policy_observation(
                    observation, scale, include_stop_zone, delivery_case=raw.delivery_case
                )

            normalized_env = gym.wrappers.TransformObservation(action_env, transform, normalized_space)
            if training_cases:
                scheduled_env = DeliveryCaseSchedule(normalized_env, training_cases, worker)
                return Monitor(scheduled_env, info_keywords=("delivery_complete", "delivery_case_index"))
            return Monitor(normalized_env, info_keywords=("delivery_complete",))

        factories = [partial(make_training_env, worker) for worker in range(workers)]
        started = time.perf_counter()
        training_env = DummyVecEnv(factories) if workers == 1 else SubprocVecEnv(factories, start_method="spawn")
        timings["vector_setup_seconds"] = time.perf_counter() - started

        def close_training_env() -> None:
            close_started = time.perf_counter()
            training_env.close()
            timings["vector_close_seconds"] = time.perf_counter() - close_started

        cleanup.callback(close_training_env)
        rollout_steps_per_worker = PPO_ROLLOUT_STEPS // workers
        model = PPO(
            "MlpPolicy",
            training_env,
            seed=train_seed,
            device="cpu",
            n_steps=rollout_steps_per_worker,
            batch_size=64,
            learning_rate=ppo_learning_rate,
        )
        initial_imitation = None
        if initial_imitation_report is not None:
            initial_imitation = initialize_from_imitation(
                model, initial_imitation_report, observation_fields, scale, policy_actions
            )
            model.set_random_seed(train_seed)

        def evaluate_model(policy_model: PPO, label: str) -> dict:
            with make_env(label) as env:
                policy = deterministic_ppo_policy(
                    policy_model, scale, policy_actions, include_stop_zone, delivery_case=env.delivery_case
                )
                return evaluate_policy(env, policy, eval_seeds)

        before_training = evaluate_model(model, "ppo-before-training")
        print(f"PPO before training: {before_training['counts']}", flush=True)
        imitation = None
        if imitation_episodes:
            first_demo_seed = max(train_seed, max(eval_seeds)) + 1
            demo_seeds = list(range(first_demo_seed, first_demo_seed + imitation_episodes))
            with make_env("rule-demonstrations") as env:
                demo_observations, demo_actions = collect_rule_demonstrations(env, demo_seeds, policy_actions)
            demo_inputs = np.stack([normalized(observation) for observation in demo_observations])
            imitation = fit_rule_demonstrations(model.policy, demo_inputs, demo_actions)
            imitation_path = output_dir / "imitation.zip"
            model.save(imitation_path)
            imitation_evaluation = evaluate_model(PPO.load(imitation_path, device="cpu"), "ppo-after-imitation")
            imitation.update(seeds=demo_seeds, model=str(imitation_path), evaluation=imitation_evaluation)
            print(f"PPO after imitation: {imitation_evaluation['counts']}", flush=True)

        initial_policy_sha256 = policy_weights_sha256(model.policy)
        print(f"Training PPO for {steps} steps with {workers} worker(s)", flush=True)
        telemetry = TrainingTelemetry()
        learn_started = time.perf_counter()
        model.learn(total_timesteps=steps, callback=telemetry)
        timings["learn_seconds"] = time.perf_counter() - learn_started
        timings["rollout_seconds"] = sum(telemetry.durations)
        timings["other_learn_seconds"] = timings["learn_seconds"] - timings["rollout_seconds"]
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
    timings["learn_steps_per_second"] = trained_steps / timings["learn_seconds"]
    timings["learn_and_vector_seconds"] = (
        timings["vector_setup_seconds"] + timings["learn_seconds"] + timings["vector_close_seconds"]
    )
    result = {
        "training_seed": train_seed,
        "training_reward": training_reward,
        "learning_rate": ppo_learning_rate,
        "policy_actions": policy_actions,
        "workers": workers,
        "rollout_steps_per_worker": rollout_steps_per_worker,
        "rollout_batch_size": PPO_ROLLOUT_STEPS,
        "completed_rollouts": len(telemetry.durations),
        "trained_steps": trained_steps,
        "timings": timings,
        "initial_policy_sha256": initial_policy_sha256,
        "recent_stochastic_training": recent_training,
        "network_input_scale": scale.tolist(),
        "network_input_fields": observation_fields,
        "training_cases": [asdict(case) for case in training_cases or (evaluation_case,)],
        "training_case_counts": telemetry.case_counts,
        "model": str(model_path),
        "before_training": before_training,
        "after_training": evaluation,
    }
    if imitation is not None:
        result["imitation"] = imitation
    if initial_imitation is not None:
        result["initial_imitation"] = initial_imitation
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, default=DEFAULT_MISSION)
    parser.add_argument("--plugin-dir", type=Path, default=DEFAULT_PLUGIN_DIR)
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--eval-seed", type=int, default=1000)
    parser.add_argument("--two-stop-bend", action="store_true", help="Use a 30 m bend with stops at 20 m and 60 m.")
    parser.add_argument("--train-seed", type=int, default=42)
    parser.add_argument("--ppo-steps", type=int, default=0, help="Train if nonzero. Use a multiple of 128.")
    parser.add_argument("--training-reward", choices=("terminal", "progress", "departure"), default="terminal")
    parser.add_argument("--policy-actions", choices=("native", "phase"), default="native")
    parser.add_argument("--include-stop-zone", action="store_true", help="Add a stop-zone indicator to PPO observations.")
    initialization = parser.add_mutually_exclusive_group()
    initialization.add_argument("--imitation-episodes", type=int, default=0, help="Pretrain on this many fresh rule episodes.")
    initialization.add_argument(
        "--initial-imitation-report", type=Path, help="Initialize from imitation.zip next to a benchmark summary."
    )
    parser.add_argument(
        "--ppo-workers", type=int,
        help="Parallel Gym environments, a divisor of 128. Defaults to 8 for --two-stop-bend and 1 otherwise.",
    )
    parser.add_argument(
        "--training-case", type=float, nargs=2, action="append", metavar=("LENGTH_M", "STOP_M"),
        help="Rotate this route length and stop position during PPO training. May be repeated.",
    )
    parser.add_argument("--ppo-learning-rate", type=float, default=0.0003)
    parser.add_argument("--out-dir", type=Path, default=PROJECT_ROOT / "workspace" / "neutral_delivery" / "benchmark")
    args = parser.parse_args()
    if args.ppo_workers is None:
        args.ppo_workers = 8 if args.two_stop_bend else 1
    if args.episodes < 1 or args.eval_seed < 0:
        parser.error("episodes must be positive and eval-seed must be nonnegative")
    if not 0 <= args.train_seed < 2**32:
        parser.error("train-seed must be an unsigned 32-bit integer")
    if args.ppo_steps < 0 or args.ppo_steps % PPO_ROLLOUT_STEPS:
        parser.error("ppo-steps must be a nonnegative multiple of 128")
    if args.ppo_workers < 1 or PPO_ROLLOUT_STEPS % args.ppo_workers:
        parser.error("ppo-workers must be a positive divisor of 128")
    if args.imitation_episodes < 0 or (args.imitation_episodes and not args.ppo_steps):
        parser.error("imitation-episodes must be nonnegative and requires --ppo-steps")
    if args.initial_imitation_report and not args.ppo_steps:
        parser.error("initial-imitation-report requires --ppo-steps")
    if args.training_case and not args.ppo_steps:
        parser.error("training-case requires --ppo-steps")
    if args.training_case and not args.include_stop_zone:
        parser.error("training-case requires --include-stop-zone for goal-aware policy input")
    if args.training_case and args.two_stop_bend:
        parser.error("training-case defines single-stop tasks and cannot be combined with two-stop-bend")
    try:
        training_cases = tuple(DeliveryCase(*coords) for coords in args.training_case or ())
    except ValueError as error:
        parser.error(str(error))
    if len(set(training_cases)) != len(training_cases):
        parser.error("training-case must not repeat a route and stop pair")
    if not math.isfinite(args.ppo_learning_rate) or args.ppo_learning_rate <= 0:
        parser.error("ppo-learning-rate must be positive and finite")

    args.out_dir.mkdir(parents=True, exist_ok=True)
    report_dir = Path(mkdtemp(prefix="run-", dir=args.out_dir.resolve()))
    summary_path = report_dir / "summary.json"
    eval_seeds = list(range(args.eval_seed, args.eval_seed + args.episodes))
    evaluation_case = TWO_STOP_BEND if args.two_stop_bend else DeliveryCase()

    def make_env(label: str) -> AfsimNeutralDeliveryEnv:
        return AfsimNeutralDeliveryEnv(
            mission=args.mission, plugin_dir=args.plugin_dir, run_root=report_dir / label, **asdict(evaluation_case)
        )

    with make_env("rule") as env:
        rule = evaluate_policy(env, partial(rule_action, delivery_case=evaluation_case), eval_seeds)
    rule_passed = rule["counts"]["delivered"] == args.episodes
    report = {
        "rule_passed": rule_passed,
        "scenario": "two_stop_bend" if args.two_stop_bend else "fixed_delivery_route",
        "evaluation_seeds": eval_seeds,
        "rule": rule,
        "ppo_requested_steps": args.ppo_steps,
        "ppo_requested_training_reward": args.training_reward,
        "ppo_requested_policy_actions": args.policy_actions,
        "ppo_requested_stop_zone": args.include_stop_zone,
        "ppo_requested_imitation_episodes": args.imitation_episodes,
        "ppo_requested_learning_rate": args.ppo_learning_rate,
        "ppo_requested_workers": args.ppo_workers,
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
                imitation_episodes=args.imitation_episodes,
                ppo_learning_rate=args.ppo_learning_rate,
                workers=args.ppo_workers,
                initial_imitation_report=args.initial_imitation_report,
                training_cases=training_cases,
            )
        except Exception as error:
            report["ppo_error"] = str(error)
            raise
        finally:
            summary_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0 if rule_passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
