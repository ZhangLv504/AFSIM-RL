"""Evaluate deterministic rule policies against the real AFSIM environment.

The L2 opponent launches early and evades incoming missiles.  This module uses
the threat slots already present in the 36-dimensional observation to provide
an auditable defensive baseline before spending more PPO samples.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np

from afsim_rl import AfsimAirCombatEnv
from afsim_rl.scenario import SUPPORTED_INIT_PROFILES
from afsim_rl.train.make_env import DEFAULT_INIT_PROFILE, prepare_scenario

HEADING_DELTAS_DEG = (-45.0, -15.0, 0.0, 15.0, 45.0)


def _wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _nearest_heading_action(error_rad: float) -> int:
    """Map a relative desired heading to the closest available macro action."""
    error_deg = math.degrees(_wrap_pi(error_rad))
    return min(range(len(HEADING_DELTAS_DEG)), key=lambda index: abs(HEADING_DELTAS_DEG[index] - error_deg))


def wilson_lower_bound(wins: int, episodes: int, z: float = 1.959963984540054) -> float:
    """Return the two-sided 95% Wilson lower bound for a binomial rate."""
    if episodes <= 0:
        return 0.0
    rate = wins / episodes
    denominator = 1.0 + (z * z / episodes)
    centre = rate + (z * z / (2.0 * episodes))
    margin = z * math.sqrt((rate * (1.0 - rate) / episodes) + (z * z / (4.0 * episodes * episodes)))
    return (centre - margin) / denominator


def distinct_event_sequences(results: Sequence[dict[str, object]]) -> int:
    """统计完全相同（含事件时间戳）的整局轨迹去重数，用于识别“多种子实际是同一局”的伪样本。"""
    signatures = {";".join(str(event) for event in result.get("events", [])) for result in results}  # type: ignore[union-attr]
    return len(signatures)


def compact_initial_conditions(info: dict[str, object]) -> dict[str, float] | None:
    """把 reset info 里的初始态势压缩成评估报告字段（不进入策略观测）。"""
    conditions = info.get("initial_conditions")
    if not isinstance(conditions, dict):
        return None
    blue = conditions["blue"]
    red = conditions["red"]
    return {
        "range_km": round(float(conditions["range_km"]), 2),
        "bearing_deg": round(float(conditions["bearing_deg"]), 1),
        "blue_heading_deg": round(float(blue["heading_deg"]), 1),
        "red_heading_deg": round(float(red["heading_deg"]), 1),
        "blue_alt_m": round(float(blue["altitude_m"])),
        "red_alt_m": round(float(red["altitude_m"])),
        "blue_speed_mps": round(float(blue["speed_mps"]), 1),
        "red_speed_mps": round(float(red["speed_mps"]), 1),
    }


@dataclass
class RulePolicy:
    """Small deterministic policy used to establish scenario feasibility.

    ``notch`` turns perpendicular to the nearest missile, while ``drag`` turns
    away from it.  The notch side is latched for the lifetime of a threat so
    small bearing changes cannot make the aircraft oscillate left/right.
    """

    strategy: str = "notch"
    fire_range_norm: float = 1.0
    max_in_flight: int = 2
    _notch_side: int | None = None

    def reset(self) -> None:
        self._notch_side = None

    def predict(self, observation: Sequence[float], action_mask: Sequence[int]) -> np.ndarray:
        if self.strategy not in {"pursuit", "notch", "drag"}:
            raise ValueError(f"unsupported rule strategy: {self.strategy!r}")
        if len(observation) < 36:
            raise ValueError("rule policy requires the 36-dimensional observation")
        if len(action_mask) < 15:
            raise ValueError("rule policy requires the 15-dimensional action mask")

        has_track = float(observation[14]) > 0.5
        closing_threats = [
            base
            for base in (24, 29)
            if float(observation[base]) > 0.5 and float(observation[base + 4]) > 0.0
        ]
        threat_base = min(closing_threats, key=lambda base: float(observation[base + 1]), default=None)
        threat_active = threat_base is not None
        relative_error = 0.0

        if threat_active and self.strategy in {"notch", "drag"}:
            assert threat_base is not None
            threat_bearing = math.atan2(
                float(observation[threat_base + 2]), float(observation[threat_base + 3])
            )
            if self.strategy == "drag":
                relative_error = _wrap_pi(threat_bearing + math.pi)
            else:
                if self._notch_side is None:
                    left = _wrap_pi(threat_bearing - (math.pi / 2.0))
                    right = _wrap_pi(threat_bearing + (math.pi / 2.0))
                    self._notch_side = -1 if abs(left) < abs(right) else 1
                relative_error = _wrap_pi(threat_bearing + self._notch_side * (math.pi / 2.0))
        elif has_track:
            relative_error = math.atan2(float(observation[16]), float(observation[17]))
            self._notch_side = None
        else:
            self._notch_side = None

        heading = _nearest_heading_action(relative_error)
        altitude = 1  # hold
        speed = 2 if threat_active else 1  # accelerate while defending
        radar = 1  # on
        in_flight = max(0.0, float(observation[12])) * self.max_in_flight
        fire = (
            1
            if bool(action_mask[14])
            and has_track
            and float(observation[15]) <= self.fire_range_norm
            and in_flight < self.max_in_flight
            else 0
        )
        return np.asarray([heading, altitude, speed, radar, fire], dtype=np.int64)


def run_episode(
    policy: RulePolicy, scenario: Path, seed: int, max_steps: int, init_profile: str = DEFAULT_INIT_PROFILE
) -> dict[str, object]:
    env = AfsimAirCombatEnv(scenario_path=scenario, max_steps=max_steps, init_profile=init_profile)
    policy.reset()
    try:
        observation, info = env.reset(seed=seed)
        initial_conditions = compact_initial_conditions(info)
        total_reward = 0.0
        steps = 0
        event_history: list[str] = []
        minimum_threat_range = 1.0
        while True:
            action = policy.predict(observation, info["action_mask"])
            observation, reward, terminated, truncated, info = env.step(action)
            total_reward += float(reward)
            steps += 1
            event_history.extend(str(event) for event in info.get("events", []))
            if float(observation[24]) > 0.5:
                minimum_threat_range = min(minimum_threat_range, float(observation[25]))
            if terminated or truncated:
                break
        return {
            "seed": seed,
            "outcome": info.get("outcome", "unknown"),
            "return": round(total_reward, 3),
            "steps": steps,
            "done_reason": info.get("done_reason", ""),
            "minimum_threat_range_norm": round(minimum_threat_range, 6),
            "initial_conditions": initial_conditions,
            "events": event_history,
        }
    finally:
        env.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Evaluate an auditable rule policy on the AFSIM 1v1 environment")
    parser.add_argument("--strategy", default="notch", choices=["pursuit", "notch", "drag"])
    parser.add_argument("--opponent", default="l2", choices=["l0", "l1", "l2"])
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--max-steps", type=int, default=300)
    parser.add_argument("--seed-start", type=int, default=2000)
    parser.add_argument("--fire-range-km", type=float, default=150.0, help="规则策略允许发射的最大目标距离")
    parser.add_argument("--max-in-flight", type=int, default=2, choices=[1, 2])
    parser.add_argument("--scenario", default="", help="可选：直接使用指定场景，不再生成对手档位变体")
    parser.add_argument(
        "--init-profile",
        default=DEFAULT_INIT_PROFILE,
        choices=list(SUPPORTED_INIT_PROFILES),
        help="初始态势采样档位：design=按 seed 随机化（默认），fixed=模板固定开局",
    )
    parser.add_argument("--out", default="")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.episodes <= 0:
        raise ValueError("--episodes must be positive")
    scenario = Path(args.scenario).resolve() if args.scenario else prepare_scenario(args.opponent)
    if args.fire_range_km <= 0.0:
        raise ValueError("--fire-range-km must be positive")
    policy = RulePolicy(
        args.strategy,
        fire_range_norm=args.fire_range_km / 150.0,
        max_in_flight=args.max_in_flight,
    )
    results = [
        run_episode(policy, scenario, args.seed_start + offset, args.max_steps, args.init_profile)
        for offset in range(args.episodes)
    ]
    wins = sum(result["outcome"] == "win" for result in results)
    losses = sum(result["outcome"] in {"loss", "crashed", "out_of_bounds"} for result in results)
    draws = len(results) - wins - losses
    summary = {
        "strategy": args.strategy,
        "opponent": args.opponent,
        "init_profile": args.init_profile,
        "episodes": len(results),
        "distinct_event_sequences": distinct_event_sequences(results),
        "wins": wins,
        "losses": losses,
        "draws": draws,
        "win_rate": round(wins / len(results), 4),
        "wilson_lower_95": round(wilson_lower_bound(wins, len(results)), 4),
        "mean_return": round(sum(float(result["return"]) for result in results) / len(results), 3),
        "results": results,
    }
    rendered = json.dumps(summary, ensure_ascii=False, indent=2)
    print(rendered)
    if args.out:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(rendered, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
