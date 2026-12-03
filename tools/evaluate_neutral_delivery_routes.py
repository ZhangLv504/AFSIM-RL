"""Compare frozen checkpoints on the original task and unseen route, stop, speed, or bend settings."""

from __future__ import annotations

import argparse
import hashlib
import json
from collections.abc import Callable
from dataclasses import asdict, replace
from functools import partial
from pathlib import Path
from tempfile import mkdtemp

import numpy as np

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    DEFAULT_ROUTE_LENGTH_M,
    PROJECT_ROOT,
    REQUIRED_STOP_SECONDS,
    STOP_TOLERANCE_M,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
    DeliveryCase,
)
from tools.benchmark_neutral_delivery import (
    TWO_STOP_BEND,
    PhaseAction,
    Policy,
    deterministic_ppo_policy,
    evaluate_policy,
    rule_action,
)

DEFAULT_LENGTHS_M = (80.0, 95.0, 118.0)
LENGTH_TOLERANCE_M = 0.05
SPEED_TOLERANCE_MPS = 0.01
PolicyForCase = Callable[[DeliveryCase], Policy]


def sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def load_frozen_policy(benchmark: Path, env: AfsimNeutralDeliveryEnv) -> tuple[dict, PolicyForCase]:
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

    training_cases = metadata.get("training_cases") or [asdict(DeliveryCase())]
    stop_count = len(env.delivery_case.stop_positions_m)
    if any(len(DeliveryCase(**case).stop_positions_m) != stop_count for case in training_cases):
        raise ValueError(f"Training cases do not match the checkpoint's stop count: {benchmark}")
    description = {
        "model_id": checkpoint.parent.name,
        "training_seed": metadata["training_seed"],
        "training_cases": training_cases,
        "checkpoint": str(checkpoint),
        "sha256": digest,
        "benchmark": str(benchmark),
    }

    def policy_for_case(case: DeliveryCase) -> Policy:
        return deterministic_ppo_policy(
            model, scale, actions, include_stop_zone=(fields != raw_fields), delivery_case=case
        )

    return description, policy_for_case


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


def matches_stop_trace(episode: dict, targets: tuple[float, ...]) -> bool:
    if len(targets) == 1:
        position = episode["verified_stop_position_m"]
        return episode["target_stop_position_m"] == targets[0] and (
            position is None or abs(position - targets[0]) <= STOP_TOLERANCE_M
        )

    stops = episode["verified_stops"]
    if tuple(episode["target_stop_positions_m"]) != targets or len(stops) > len(targets):
        return False
    if episode["outcome"] == "delivered" and len(stops) != len(targets):
        return False
    return all(
        stop["target_m"] == target
        and abs(stop["position_m"] - target) <= STOP_TOLERANCE_M
        and stop["stop_seconds"] == REQUIRED_STOP_SECONDS
        for stop, target in zip(stops, targets)
    ) and all(first["completed_at_s"] < second["completed_at_s"] for first, second in zip(stops, stops[1:]))


def make_holdouts(args: argparse.Namespace, original: DeliveryCase) -> tuple[str, str, list[DeliveryCase]]:
    if args.two_stop_case:
        return "combination", "case", [
            replace(
                original,
                route_length_m=length,
                stop_position_m=first_stop,
                second_stop_position_m=second_stop,
                cruise_speed_mps=speed,
            )
            for length, first_stop, second_stop, speed in args.two_stop_case
        ]
    if args.case:
        return "combination", "case", [
            replace(original, route_length_m=length, stop_position_m=stop) for length, stop in args.case
        ]
    if args.bend_m:
        return "bend", "bend", [replace(original, bend_at_m=bend) for bend in args.bend_m]
    if args.speed_mps:
        return "cruise_speed", "speed", [replace(original, cruise_speed_mps=speed) for speed in args.speed_mps]
    if args.stop_m:
        return "stop_position", "stop", [replace(original, stop_position_m=stop) for stop in args.stop_m]
    if args.second_stop_m:
        return "second_stop_position", "second-stop", [
            replace(original, second_stop_position_m=stop) for stop in args.second_stop_m
        ]
    return "route_length", "holdout", [
        replace(original, route_length_m=length) for length in args.route_m or DEFAULT_LENGTHS_M
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--benchmark-report", type=Path, action="append", required=True, help="A summary.json next to ppo.zip.")
    parser.add_argument("--two-stop-bend", action="store_true", help="Use the two-stop bend as the original route.")
    holdout = parser.add_mutually_exclusive_group()
    holdout.add_argument("--route-m", type=float, nargs="+", help="Unseen lengths, with the original stop position.")
    holdout.add_argument("--stop-m", type=float, nargs="+", help="Unseen first stop positions on the original route.")
    holdout.add_argument("--second-stop-m", type=float, nargs="+", help="Unseen second stops with --two-stop-bend.")
    holdout.add_argument("--speed-mps", type=float, nargs="+", help="Unseen cruise speeds on the original route and stop.")
    holdout.add_argument("--bend-m", type=float, nargs="+", help="Place one right-angle bend at this route distance.")
    holdout.add_argument(
        "--case", type=float, nargs=2, action="append", metavar=("LENGTH_M", "STOP_M"),
        help="Unseen length and stop combination. May be repeated.",
    )
    holdout.add_argument(
        "--two-stop-case", type=float, nargs=4, action="append",
        metavar=("LENGTH_M", "FIRST_STOP_M", "SECOND_STOP_M", "SPEED_MPS"),
        help="Unseen length, stop positions and speed with --two-stop-bend. May be repeated.",
    )
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--eval-seed", type=int, default=2000)
    parser.add_argument("--mission", type=Path, default=DEFAULT_MISSION)
    parser.add_argument("--plugin-dir", type=Path, default=DEFAULT_PLUGIN_DIR)
    parser.add_argument("--out-dir", type=Path, default=PROJECT_ROOT / "workspace" / "neutral_delivery" / "route-evaluation")
    args = parser.parse_args()
    if args.episodes < 1 or args.eval_seed < 0:
        parser.error("episodes must be positive and eval-seed must be nonnegative")
    if args.second_stop_m and not args.two_stop_bend:
        parser.error("second-stop-m requires --two-stop-bend")
    if args.two_stop_case and not args.two_stop_bend:
        parser.error("two-stop-case requires --two-stop-bend")
    original_case = TWO_STOP_BEND if args.two_stop_bend else DeliveryCase()
    try:
        holdout_dimension, prefix, holdouts = make_holdouts(args, original_case)
    except ValueError as error:
        parser.error(str(error))
    if any(
        same_delivery_case(case, other)
        for index, case in enumerate(holdouts)
        for other in [original_case, *holdouts[:index]]
    ):
        parser.error("Holdouts must be distinct from each other and the original case")
    if args.stop_m or args.second_stop_m:
        stop_index = 1 if args.second_stop_m else 0
        stop_positions = sorted(case.stop_positions_m[stop_index] for case in [original_case, *holdouts])
        if any(right - left <= 2 * STOP_TOLERANCE_M for left, right in zip(stop_positions, stop_positions[1:])):
            parser.error("Holdout stop zones must not overlap each other or the original zone")
    cases = [("original", original_case)]
    cases.extend((f"{prefix}-{index}", case) for index, case in enumerate(holdouts, 1))

    import torch

    torch.set_num_threads(1)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    output = Path(mkdtemp(prefix="run-", dir=args.out_dir.resolve()))
    seeds = list(range(args.eval_seed, args.eval_seed + args.episodes))

    def make_env(label: str, case: DeliveryCase) -> AfsimNeutralDeliveryEnv:
        return AfsimNeutralDeliveryEnv(
            mission=args.mission, plugin_dir=args.plugin_dir, run_root=output / label, **asdict(case)
        )

    with make_env("checkpoint-spec", original_case) as env:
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
            rule = evaluate_policy(env, partial(rule_action, delivery_case=case), seeds)
        measured_m = rule["episodes"][0]["route_length_m"]
        model_results = []
        for model_index, (description, policy_for_case) in enumerate(checkpoints):
            with make_env(f"{label}/ppo-{model_index + 1}", case) as env:
                result = evaluate_policy(env, policy_for_case(case), seeds)
            model_results.append(
                {"model_id": description["model_id"], "training_seed": description["training_seed"], **result}
            )
        report["routes"].append(
            {
                "label": label,
                "nominal_m": case.route_length_m,
                "measured_m": measured_m,
                "stop_position_m": case.stop_position_m,
                "stop_positions_m": case.stop_positions_m,
                "cruise_speed_mps": case.cruise_speed_mps,
                "bend_at_m": case.bend_at_m,
                "rule": rule,
                "models": model_results,
            }
        )
        summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
        stops = ", ".join(f"{stop:g}" for stop in case.stop_positions_m)
        print(
            f"{label} {measured_m:.2f} m stops={stops} m "
            f"speed={case.cruise_speed_mps:g} m/s: rule {rule['counts']}; "
            + "; ".join(f"PPO {model['model_id']} {model['counts']}" for model in model_results),
            flush=True,
        )

    original, *holdout_routes = report["routes"]
    report["checks"] = {
        "holdouts_disjoint_from_training": True,
        "matched_routes": all(
            route_length_matches(episode["route_length_m"], route["measured_m"])
            for route in report["routes"]
            for result in (route["rule"], *route["models"])
            for episode in result["episodes"]
        ),
        "matched_stop_zones": all(
            matches_stop_trace(episode, route["stop_positions_m"])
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
            and route["stop_positions_m"] == original["stop_positions_m"]
            and route["cruise_speed_mps"] == original["cruise_speed_mps"]
            for route in holdout_routes
        )
    elif args.speed_mps:
        report["checks"]["fixed_route_and_stop"] = all(
            route_length_matches(route["measured_m"], original["measured_m"])
            and route["stop_positions_m"] == original["stop_positions_m"]
            for route in holdout_routes
        )
    elif args.case or args.two_stop_case:
        report["checks"]["requested_holdout_lengths"] = all(
            route_length_matches(route["measured_m"], route["nominal_m"]) for route in holdout_routes
        )
    elif args.stop_m or args.second_stop_m:
        report["checks"]["fixed_route_length"] = all(
            route_length_matches(route["measured_m"], original["measured_m"]) for route in holdout_routes
        )
    else:
        report["checks"]["distinct_holdout_lengths"] = all(
            route_length_matches(route["measured_m"], route["nominal_m"])
            and not route_length_matches(route["measured_m"], original["measured_m"])
            for route in holdout_routes
        ) and all(
            not route_length_matches(route["measured_m"], other["measured_m"])
            for index, route in enumerate(holdout_routes)
            for other in holdout_routes[:index]
        )
    if args.speed_mps or args.two_stop_case:
        report["checks"]["delivered_episodes_restored_speed"] = all(
            speed is not None and abs(speed - route["cruise_speed_mps"]) <= SPEED_TOLERANCE_MPS
            for route in report["routes"]
            for result in (route["rule"], *route["models"])
            for episode in result["episodes"]
            if episode["outcome"] == "delivered"
            for speed in (
                [stop.get("resume_speed_mps") for stop in episode["verified_stops"]]
                if "verified_stops" in episode else [episode["first_resume_speed_mps"]]
            )
        )
    if args.bend_m or args.two_stop_bend:
        report["checks"]["delivered_bend_traces_verified"] = all(
            episode["target_bend_at_m"] == route["bend_at_m"]
            and episode["entered_second_leg"] is True
            and episode["progress_is_monotone"]
            for route in report["routes"]
            if route["bend_at_m"] is not None
            for result in (route["rule"], *route["models"])
            for episode in result["episodes"]
            if episode["outcome"] == "delivered"
        )
    report["holdout_models_passed"] = all(
        model["success_rate"] == 1.0 for route in holdout_routes for model in route["models"]
    )
    summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0 if all(report["checks"].values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
