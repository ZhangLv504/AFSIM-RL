"""评估已训练策略：按固定种子逐局跑真引擎，输出胜率与事件统计。

用法示例::

    .\\.venv\\Scripts\\python.exe -m afsim_rl.train.evaluate --model workspace/m2/smoke_l1.zip --seeds 5
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from sb3_contrib import MaskablePPO

from afsim_rl import AfsimAirCombatEnv
from afsim_rl.train.make_env import prepare_scenario
from afsim_rl.train.rule_baseline import wilson_lower_bound


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Evaluate a MaskablePPO policy on the AFSIM 1v1 environment")
    parser.add_argument("--model", required=True)
    parser.add_argument("--opponent", default="l1", choices=["l0", "l1", "l2"])
    parser.add_argument("--episodes", type=int, default=5)
    parser.add_argument("--max-steps", type=int, default=300)
    parser.add_argument("--seed-start", type=int, default=1000)
    parser.add_argument("--out", default="")
    return parser.parse_args()


def run_episode(model: MaskablePPO, scenario: Path, seed: int, max_steps: int) -> dict[str, object]:
    env = AfsimAirCombatEnv(scenario_path=scenario, max_steps=max_steps)
    try:
        obs, info = env.reset(seed=seed)
        total_reward = 0.0
        steps = 0
        event_history: list[str] = []
        action_projections = 0
        while True:
            action, _ = model.predict(obs, action_masks=info["action_mask"], deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)
            total_reward += float(reward)
            steps += 1
            event_history.extend(str(event) for event in info.get("events", []))
            action_projections += int(bool(info.get("action_projected", False)))
            if terminated or truncated:
                break
        return {
            "seed": seed,
            "outcome": info.get("outcome", "unknown"),
            "return": round(total_reward, 3),
            "steps": steps,
            "done_reason": info.get("done_reason", ""),
            "action_projections": action_projections,
            "events": event_history,
        }
    finally:
        env.close()


def main() -> int:
    args = parse_args()
    scenario = prepare_scenario(args.opponent)
    model = MaskablePPO.load(args.model, device="cpu")

    results = [
        run_episode(model, scenario, args.seed_start + offset, args.max_steps)
        for offset in range(args.episodes)
    ]
    wins = sum(1 for item in results if item["outcome"] == "win")
    losses = sum(1 for item in results if item["outcome"] == "loss")
    draws = len(results) - wins - losses
    summary = {
        "opponent": args.opponent,
        "episodes": len(results),
        "wins": wins,
        "losses": losses,
        "draws": draws,
        "win_rate": round(wins / len(results), 4) if results else 0.0,
        "wilson_lower_95": round(wilson_lower_bound(wins, len(results)), 4),
        "hard_violations": sum(
            result["outcome"] in {"crashed", "out_of_bounds"} or int(result["action_projections"]) > 0
            for result in results
        ),
        "mean_return": round(sum(float(item["return"]) for item in results) / len(results), 3) if results else 0.0,
        "results": results,
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))

    if args.out:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
