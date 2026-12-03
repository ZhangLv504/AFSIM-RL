"""Run and verify a fixed Gym trajectory against the local AFSIM engine."""

from __future__ import annotations

import argparse
import json
from collections.abc import Iterable
from pathlib import Path
from tempfile import mkdtemp

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    PROJECT_ROOT,
    AfsimNeutralDeliveryEnv,
    DeliveryAction,
)

FIXED_ACTIONS = (
    DeliveryAction.CONTINUE,
    DeliveryAction.CONTINUE,
    DeliveryAction.HOLD,
    DeliveryAction.CONTINUE,
    DeliveryAction.RESUME,
)


def record_trajectory(
    env: AfsimNeutralDeliveryEnv, seed: int, actions: Iterable[DeliveryAction]
) -> tuple[list[dict], Path]:
    observation, info = env.reset(seed=seed)
    assert env.last_run is not None
    run_dir = env.last_run.directory
    rows = [
        {
            "action": "RESET",
            **dict(zip(env.observation_fields, observation.tolist(), strict=True)),
            **info,
        }
    ]
    pending_actions = iter(actions)
    while True:
        action = next(pending_actions, DeliveryAction.CONTINUE)
        observation, reward, terminated, truncated, info = env.step(action)
        rows.append(
            {
                "action": action.name,
                **dict(zip(env.observation_fields, observation.tolist(), strict=True)),
                **info,
                "reward": reward,
                "terminated": terminated,
                "truncated": truncated,
            }
        )
        if terminated or truncated:
            return rows, run_dir


def verify_trajectory(env: AfsimNeutralDeliveryEnv, seed: int) -> dict:
    fixed, fixed_dir = record_trajectory(env, seed, FIXED_ACTIONS)
    replay, replay_dir = record_trajectory(env, seed, FIXED_ACTIONS)
    reference, reference_dir = record_trajectory(env, seed, ())
    checks = {
        "same_seed_replay": fixed == replay,
        "one_second_per_step": [row["simulation_seconds"] for row in fixed] == list(range(len(fixed))),
        "moves_after_reset": len(fixed) >= 3
        and 0 <= fixed[0]["position_m"] < fixed[1]["position_m"] < fixed[2]["position_m"],
        "stationary_during_stop": len(fixed) >= 5
        and all(
            row["holding"] == 1
            and row["speed_mps"] <= 0.01
            and abs(row["position_m"] - fixed[2]["position_m"]) <= 0.01
            and abs(row["remaining_m"] - fixed[2]["remaining_m"]) <= 0.01
            for row in fixed[3:5]
        )
        and [row["stop_seconds"] for row in fixed[3:5]] == [1, 2],
        "resumes_from_stop_point": len(fixed) >= 6
        and len(reference) >= 4
        and fixed[5]["holding"] == 0
        and abs(fixed[5]["speed_mps"] - reference[3]["speed_mps"]) <= 0.01
        and abs(fixed[5]["position_m"] - reference[3]["position_m"]) <= 0.01,
        "reaches_destination_after_stop": fixed[-1].get("terminated") is True
        and fixed[-1]["delivery_complete"]
        and fixed[-1]["reward"] == 1.0,
        "skipping_stop_fails_delivery": reference[-1].get("terminated") is True
        and not reference[-1]["delivery_complete"]
        and reference[-1]["reward"] == -1.0,
    }
    return {
        "passed": all(checks.values()),
        "seed": seed,
        "checks": checks,
        "trajectory": fixed,
        "replay": replay,
        "no_stop_reference": reference,
        "run_directories": [str(path) for path in (fixed_dir, replay_dir, reference_dir)],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, default=DEFAULT_MISSION)
    parser.add_argument("--plugin-dir", type=Path, default=DEFAULT_PLUGIN_DIR)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out-dir", type=Path, default=PROJECT_ROOT / "workspace" / "neutral_delivery" / "acceptance")
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    report_dir = Path(mkdtemp(prefix="run-", dir=args.out_dir))
    with AfsimNeutralDeliveryEnv(mission=args.mission, plugin_dir=args.plugin_dir, run_root=report_dir / "engine") as env:
        report = verify_trajectory(env, args.seed)
    summary = report_dir / "summary.json"
    summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
    for name, passed in report["checks"].items():
        print(f"{name}: {'PASS' if passed else 'FAIL'}")
    print(f"summary={summary.resolve()}")
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
