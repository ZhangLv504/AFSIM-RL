"""Compare frozen checkpoints on the original task and unseen route, stop, speed, or bend settings."""

from __future__ import annotations

import argparse
import hashlib
import json
from collections.abc import Callable
from dataclasses import asdict
from functools import partial
from pathlib import Path
from tempfile import mkdtemp

import numpy as np

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    DEFAULT_ROUTE_LENGTH_M,
    MAX_ROUTE_LENGTH_M,
    MIN_ROUTE_LENGTH_M,
    PROJECT_ROOT,
    STOP_POSITION_M,
    STOP_TOLERANCE_M,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
    DeliveryCase,
)
from tools.benchmark_neutral_delivery import PhaseAction, Policy, deterministic_ppo_policy, evaluate_policy, rule_action

DEFAULT_LENGTHS_M = (80.0, 95.0, 118.0)
LENGTH_TOLERANCE_M = 0.05
SPEED_TOLERANCE_MPS = 0.01
PolicyForStop = Callable[[float], Policy]


def sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def load_frozen_policy(benchmark: Path, env: AfsimNeutralDeliveryEnv) -> tuple[dict, PolicyForStop]:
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
        "model_id": checkpoint.parent.name,
        "training_seed": metadata["training_seed"],
        "training_cases": metadata.get("training_cases") or [asdict(DeliveryCase())],
        "checkpoint": str(checkpoint),
        "sha256": digest,
        "benchmark": str(benchmark),
    }
    def policy_for_stop(stop_position_m: float) -> Policy:
        return deterministic_ppo_policy(
            model, scale, actions, include_stop_zone=(fields != raw_fields), stop_position_m=stop_position_m
        )

    return description, policy_for_stop


def route_length_matches(measured_m: float, nominal_m: float) -> bool:
    return abs(measured_m - nominal_m) <= LENGTH_TOLERANCE_M


def same_delivery_case(first: DeliveryCase, second: DeliveryCase) -> bool:
    first_length = DEFAULT_ROUTE_LENGTH_M if first.route_length_m is None else first.route_length_m
    second_length = DEFAULT_ROUTE_LENGTH_M if second.route_length_m is None else second.route_length_m
    same_bend = first.bend_at_m == second.bend_at_m or (
        first.bend_at_m is not None and second.bend_at_m is not None
        and route_length_matches(first.bend_at_m, second.bend_at_m)
    )
    return (
        route_length_matches(first_length, second_length)
        and first.stop_positions_m == second.stop_positions_m
        and abs(first.cruise_speed_mps - second.cruise_speed_mps) <= SPEED_TOLERANCE_MPS
        and same_bend
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--benchmark-report", type=Path, action="append", required=True, help="A summary.json next to ppo.zip.")
    holdout = parser.add_mutually_exclusive_group()
    holdout.add_argument("--route-m", type=float, nargs="+", help="Unseen lengths, with the original stop position.")
    holdout.add_argument("--stop-m", type=float, nargs="+", help="Unseen stop positions, with the original route length.")
    holdout.add_argument("--speed-mps", type=float, nargs="+", help="Unseen cruise speeds on the original route and stop.")
    holdout.add_argument("--bend-m", type=float, nargs="+", help="Add one right-angle bend at this route distance.")
    holdout.add_argument(
        "--case", type=float, nargs=2, action="append", metavar=("LENGTH_M", "STOP_M"),
        help="Unseen length and stop combination. May be repeated.",
    )
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--eval-seed", type=int, default=2000)
    parser.add_argument("--mission", type=Path, default=DEFAULT_MISSION)
    parser.add_argument("--plugin-dir", type=Path, default=DEFAULT_PLUGIN_DIR)
    parser.add_argument("--out-dir", type=Path, default=PROJECT_ROOT / "workspace" / "neutral_delivery" / "route-evaluation")
    args = parser.parse_args()
    if args.episodes < 1 or args.eval_seed < 0:
        parser.error("episodes must be positive and eval-seed must be nonnegative")
    lengths = args.route_m or DEFAULT_LENGTHS_M
    if any(not MIN_ROUTE_LENGTH_M <= length <= MAX_ROUTE_LENGTH_M for length in lengths):
        parser.error(f"route-m must be within {MIN_ROUTE_LENGTH_M:g}–{MAX_ROUTE_LENGTH_M:g} m")
    if len(set(lengths)) != len(lengths):
        parser.error("route-m must contain distinct lengths")
    cases = [("original", DeliveryCase())]
    if args.bend_m:
        try:
            bend_cases = [DeliveryCase(bend_at_m=bend) for bend in args.bend_m]
        except ValueError as error:
            parser.error(str(error))
        if any(
            same_delivery_case(case, other)
            for index, case in enumerate(bend_cases)
            for other in bend_cases[:index]
        ):
            parser.error("bend-m must give distinct bend positions")
        cases.extend((f"bend-{index}", case) for index, case in enumerate(bend_cases, 1))
        holdout_dimension = "bend"
    elif args.speed_mps:
        try:
            speed_cases = [DeliveryCase(cruise_speed_mps=speed) for speed in args.speed_mps]
        except ValueError as error:
            parser.error(str(error))
        if any(
            same_delivery_case(case, other)
            for index, case in enumerate(speed_cases)
            for other in [DeliveryCase(), *speed_cases[:index]]
        ):
            parser.error("speed-mps must give distinct speeds that differ from the original")
        cases.extend((f"speed-{index}", case) for index, case in enumerate(speed_cases, 1))
        holdout_dimension = "cruise_speed"
    elif args.case:
        try:
            combinations = [DeliveryCase(*coords) for coords in args.case]
        except ValueError as error:
            parser.error(str(error))
        if any(
            same_delivery_case(case, other)
            for index, case in enumerate(combinations)
            for other in [DeliveryCase(), *combinations[:index]]
        ):
            parser.error("case must give distinct length and stop combinations that differ from the original")
        cases.extend((f"case-{index}", case) for index, case in enumerate(combinations, 1))
        holdout_dimension = "combination"
    elif args.stop_m:
        if any(not STOP_TOLERANCE_M < stop < DEFAULT_ROUTE_LENGTH_M - STOP_TOLERANCE_M for stop in args.stop_m):
            parser.error("stop zones must be strictly inside the original route")
        stop_positions = sorted([STOP_POSITION_M, *args.stop_m])
        if any(right - left <= 2 * STOP_TOLERANCE_M for left, right in zip(stop_positions, stop_positions[1:])):
            parser.error("stop-m must give non-overlapping stop zones, including the original zone")
        cases.extend((f"stop-{index}", DeliveryCase(stop_position_m=stop)) for index, stop in enumerate(args.stop_m, 1))
        holdout_dimension = "stop_position"
    else:
        cases.extend((f"holdout-{index}", DeliveryCase(route_length_m=length)) for index, length in enumerate(lengths, 1))
        holdout_dimension = "route_length"

    import torch

    torch.set_num_threads(1)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    output = Path(mkdtemp(prefix="run-", dir=args.out_dir.resolve()))
    seeds = list(range(args.eval_seed, args.eval_seed + args.episodes))

    def make_env(label: str, case: DeliveryCase = DeliveryCase()) -> AfsimNeutralDeliveryEnv:
        return AfsimNeutralDeliveryEnv(
            mission=args.mission, plugin_dir=args.plugin_dir, run_root=output / label,
            route_length_m=case.route_length_m, stop_position_m=case.stop_position_m,
            cruise_speed_mps=case.cruise_speed_mps,
            bend_at_m=case.bend_at_m,
        )

    with make_env("checkpoint-spec") as env:
        checkpoints = [load_frozen_policy(path.resolve(), env) for path in args.benchmark_report]
    for _, candidate in cases[1:]:
        for description, _ in checkpoints:
            if any(same_delivery_case(candidate, DeliveryCase(**seen)) for seen in description["training_cases"]):
                parser.error(f"Holdout {candidate} overlaps training cases in {description['benchmark']}")
    report = {
        "evaluation_seeds": seeds,
        "holdout_dimension": holdout_dimension,
        "models": [description for description, _ in checkpoints],
        "routes": [],
    }
    summary = output / "summary.json"
    print(f"summary={summary}", flush=True)
    for label, case in cases:
        with make_env(f"{label}/rule", case) as env:
            rule = evaluate_policy(env, partial(rule_action, stop_position_m=case.stop_position_m), seeds)
        measured_m = rule["episodes"][0]["route_length_m"]
        model_results = []
        for model_index, (description, policy_for_stop) in enumerate(checkpoints):
            with make_env(f"{label}/ppo-{model_index + 1}", case) as env:
                result = evaluate_policy(env, policy_for_stop(case.stop_position_m), seeds)
            model_results.append(
                {"model_id": description["model_id"], "training_seed": description["training_seed"], **result}
            )
        report["routes"].append(
            {
                "label": label,
                "nominal_m": case.route_length_m,
                "measured_m": measured_m,
                "stop_position_m": case.stop_position_m,
                "cruise_speed_mps": case.cruise_speed_mps,
                "bend_at_m": case.bend_at_m,
                "rule": rule,
                "models": model_results,
            }
        )
        summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(
            f"{label} {measured_m:.2f} m stop={case.stop_position_m:g} m "
            f"speed={case.cruise_speed_mps:g} m/s: rule {rule['counts']}; "
            + "; ".join(f"PPO {model['model_id']} {model['counts']}" for model in model_results),
            flush=True,
        )

    original, *holdouts = report["routes"]
    report["checks"] = {
        "holdouts_disjoint_from_training": True,
        "matched_routes": all(
            route_length_matches(episode["route_length_m"], route["measured_m"])
            for route in report["routes"]
            for result in (route["rule"], *route["models"])
            for episode in result["episodes"]
        ),
        "matched_stop_zones": all(
            episode["target_stop_position_m"] == route["stop_position_m"]
            and (
                episode["verified_stop_position_m"] is None
                or abs(episode["verified_stop_position_m"] - route["stop_position_m"]) <= STOP_TOLERANCE_M
            )
            for route in report["routes"]
            for result in (route["rule"], *route["models"])
            for episode in result["episodes"]
        ),
        "matched_initial_speeds": all(
            abs(episode["initial_speed_mps"] - route["cruise_speed_mps"]) <= SPEED_TOLERANCE_MPS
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
    if args.bend_m:
        report["checks"]["fixed_route_length_stop_and_speed"] = all(
            route_length_matches(route["measured_m"], original["measured_m"])
            and route["stop_position_m"] == original["stop_position_m"]
            and route["cruise_speed_mps"] == original["cruise_speed_mps"]
            for route in holdouts
        )
        report["checks"]["delivered_bend_traces_verified"] = all(
            episode["target_bend_at_m"] == route["bend_at_m"]
            and episode["entered_second_leg"] is True
            and episode["progress_is_monotone"]
            for route in holdouts
            for result in (route["rule"], *route["models"])
            for episode in result["episodes"]
            if episode["outcome"] == "delivered"
        )
    elif args.speed_mps:
        report["checks"]["fixed_route_and_stop"] = all(
            route_length_matches(route["measured_m"], original["measured_m"])
            and route["stop_position_m"] == original["stop_position_m"]
            for route in holdouts
        )
        report["checks"]["delivered_episodes_restored_speed"] = all(
            episode["first_resume_speed_mps"] is not None
            and abs(episode["first_resume_speed_mps"] - route["cruise_speed_mps"]) <= SPEED_TOLERANCE_MPS
            for route in report["routes"]
            for result in (route["rule"], *route["models"])
            for episode in result["episodes"]
            if episode["outcome"] == "delivered"
        )
    elif args.case:
        report["checks"]["requested_holdout_lengths"] = all(
            route_length_matches(route["measured_m"], route["nominal_m"]) for route in holdouts
        )
    elif args.stop_m:
        report["checks"]["fixed_route_length"] = all(
            route_length_matches(route["measured_m"], original["measured_m"]) for route in holdouts
        )
    else:
        report["checks"]["distinct_holdout_lengths"] = all(
            route_length_matches(route["measured_m"], route["nominal_m"])
            and not route_length_matches(route["measured_m"], original["measured_m"])
            for route in holdouts
        ) and all(
            not route_length_matches(route["measured_m"], other["measured_m"])
            for index, route in enumerate(holdouts)
            for other in holdouts[:index]
        )
    report["holdout_models_passed"] = all(
        model["success_rate"] == 1.0 for route in holdouts for model in route["models"]
    )
    summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0 if all(report["checks"].values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
