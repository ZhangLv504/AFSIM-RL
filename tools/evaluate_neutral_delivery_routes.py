"""Run frozen delivery checkpoints on the original and unseen straight route lengths."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import mkdtemp

import numpy as np

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    MAX_ROUTE_LENGTH_M,
    MIN_ROUTE_LENGTH_M,
    PROJECT_ROOT,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
)
from tools.benchmark_neutral_delivery import PhaseAction, Policy, deterministic_ppo_policy, evaluate_policy, rule_action

DEFAULT_LENGTHS_M = (80.0, 95.0, 118.0)
LENGTH_TOLERANCE_M = 0.05


def sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def load_frozen_policy(benchmark: Path, env: AfsimNeutralDeliveryEnv) -> tuple[dict, Policy]:
    from stable_baselines3 import PPO

    metadata = json.loads(benchmark.read_text(encoding="utf-8"))["ppo"]
    checkpoint = benchmark.parent / "ppo.zip"
    digest = sha256(checkpoint)

    fields = tuple(metadata["network_input_fields"])
    raw_fields = env.observation_fields
    if fields not in (raw_fields, (*raw_fields, "in_stop_zone")):
        raise ValueError(f"Unsupported policy inputs in {benchmark}: {fields}")
    scale = np.array(metadata["network_input_scale"], dtype=np.float32)
    if not np.array_equal(scale, env.observation_space.high):
        raise ValueError(f"Policy input scale does not match the evaluation environment: {benchmark}")

    actions = metadata["policy_actions"]
    action_counts = {"native": len(DeliveryAction), "phase": len(PhaseAction)}
    if actions not in action_counts:
        raise ValueError(f"Unsupported action mode in {benchmark}: {actions}")
    model = PPO.load(checkpoint, device="cpu")
    if model.observation_space.shape != (len(fields),) or getattr(model.action_space, "n", None) != action_counts[actions]:
        raise ValueError(f"Checkpoint spaces do not match the benchmark metadata: {benchmark}")

    description = {
        "training_seed": metadata["training_seed"],
        "checkpoint": str(checkpoint),
        "sha256": digest,
        "benchmark": str(benchmark),
    }
    policy = deterministic_ppo_policy(model, scale, actions, include_stop_zone=(fields != raw_fields))
    return description, policy


def route_length_matches(measured_m: float, nominal_m: float) -> bool:
    return abs(measured_m - nominal_m) <= LENGTH_TOLERANCE_M


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--benchmark-report", type=Path, action="append", required=True, help="A summary.json next to ppo.zip.")
    parser.add_argument("--route-m", type=float, nargs="+", default=DEFAULT_LENGTHS_M)
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--eval-seed", type=int, default=2000)
    parser.add_argument("--mission", type=Path, default=DEFAULT_MISSION)
    parser.add_argument("--plugin-dir", type=Path, default=DEFAULT_PLUGIN_DIR)
    parser.add_argument("--out-dir", type=Path, default=PROJECT_ROOT / "workspace" / "neutral_delivery" / "route-evaluation")
    args = parser.parse_args()
    if args.episodes < 1 or args.eval_seed < 0:
        parser.error("episodes must be positive and eval-seed must be nonnegative")
    if any(not MIN_ROUTE_LENGTH_M <= length <= MAX_ROUTE_LENGTH_M for length in args.route_m):
        parser.error(f"route-m must be within {MIN_ROUTE_LENGTH_M:g}–{MAX_ROUTE_LENGTH_M:g} m")
    if len(set(args.route_m)) != len(args.route_m):
        parser.error("route-m must contain distinct lengths")

    import torch

    torch.set_num_threads(1)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    output = Path(mkdtemp(prefix="run-", dir=args.out_dir.resolve()))
    seeds = list(range(args.eval_seed, args.eval_seed + args.episodes))

    def make_env(label: str, length: float | None = None) -> AfsimNeutralDeliveryEnv:
        return AfsimNeutralDeliveryEnv(
            mission=args.mission, plugin_dir=args.plugin_dir, run_root=output / label, route_length_m=length
        )

    with make_env("checkpoint-spec") as env:
        checkpoints = [load_frozen_policy(path.resolve(), env) for path in args.benchmark_report]
    report = {
        "evaluation_seeds": seeds,
        "models": [description for description, _ in checkpoints],
        "routes": [],
    }
    summary = output / "summary.json"
    print(f"summary={summary}", flush=True)
    for route_index, length in enumerate((None, *args.route_m)):
        label = "original" if length is None else f"holdout-{route_index}"
        with make_env(f"{label}/rule", length) as env:
            rule = evaluate_policy(env, rule_action, seeds)
        measured_m = rule["episodes"][0]["route_length_m"]
        model_results = []
        for model_index, (description, policy) in enumerate(checkpoints):
            with make_env(f"{label}/ppo-{model_index + 1}", length) as env:
                result = evaluate_policy(env, policy, seeds)
            model_results.append({"training_seed": description["training_seed"], **result})
        report["routes"].append(
            {
                "label": label,
                "nominal_m": length,
                "measured_m": measured_m,
                "rule": rule,
                "models": model_results,
            }
        )
        summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(
            f"{label} {measured_m:.2f} m: rule {rule['counts']}; "
            + "; ".join(f"PPO seed {model['training_seed']} {model['counts']}" for model in model_results),
            flush=True,
        )

    original, *holdouts = report["routes"]
    report["checks"] = {
        "distinct_holdout_lengths": all(
            route_length_matches(route["measured_m"], route["nominal_m"])
            and not route_length_matches(route["measured_m"], original["measured_m"])
            for route in holdouts
        )
        and all(
            not route_length_matches(route["measured_m"], other["measured_m"])
            for index, route in enumerate(holdouts)
            for other in holdouts[:index]
        ),
        "matched_routes": all(
            route_length_matches(episode["route_length_m"], route["measured_m"])
            for route in report["routes"]
            for result in (route["rule"], *route["models"])
            for episode in result["episodes"]
        ),
        "rule_passed": all(route["rule"]["success_rate"] == 1.0 for route in report["routes"]),
        "checkpoints_unchanged": all(
            sha256(Path(description["checkpoint"])) == description["sha256"] for description, _ in checkpoints
        ),
        "original_models_reproduced": all(model["success_rate"] == 1.0 for model in original["models"]),
    }
    report["holdout_models_passed"] = all(
        model["success_rate"] == 1.0 for route in holdouts for model in route["models"]
    )
    summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0 if all(report["checks"].values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
