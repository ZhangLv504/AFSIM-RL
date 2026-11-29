"""Run the M1 Gymnasium and process-recovery acceptance probes."""

from __future__ import annotations

import json

import numpy as np
from gymnasium.utils.env_checker import check_env

from afsim_rl import AfsimAirCombatEnv


def run_normal_episode() -> dict[str, object]:
    env = AfsimAirCombatEnv(max_steps=8)
    try:
        check_env(env, skip_render_check=True)
        observation, info = env.reset(seed=20261130)
        initial = observation.copy()
        rewards: list[float] = []
        terminated = False
        truncated = False
        while not (terminated or truncated):
            mask = info["action_mask"]
            fire = 1 if mask[14] and len(rewards) == 2 else 0
            observation, reward, terminated, truncated, info = env.step(
                np.asarray([2, 1, 1, 1, fire], dtype=np.int64)
            )
            rewards.append(float(reward))
        return {
            "initial_obs_head": initial[:6].round(6).tolist(),
            "final_obs_head": observation[:6].round(6).tolist(),
            "steps": len(rewards),
            "return": round(sum(rewards), 6),
            "terminated": terminated,
            "truncated": truncated,
            "done_reason": info.get("done_reason"),
            "run_directory": str(env.run_directory),
        }
    finally:
        env.close()


def run_crash_recovery_probe() -> dict[str, object]:
    env = AfsimAirCombatEnv(max_steps=20, step_timeout=2.0)
    try:
        _, _ = env.reset(seed=99)
        process = env._process  # Probe the exact child process owned by the environment.
        assert process is not None
        process.kill()
        _, reward, terminated, truncated, info = env.step(np.asarray([2, 1, 1, 1, 0], dtype=np.int64))
        return {
            "reward": reward,
            "terminated": terminated,
            "truncated": truncated,
            "error": info.get("error"),
            "child_exit_code": process.poll(),
        }
    finally:
        env.close()


def run_boundary_terminal_probe() -> dict[str, object]:
    env = AfsimAirCombatEnv(max_steps=400)
    try:
        _, info = env.reset(seed=7)
        terminated = False
        truncated = False
        reward = 0.0
        steps = 0
        while not (terminated or truncated):
            _, reward, terminated, truncated, info = env.step(
                np.asarray([2, 1, 1, 1, 0], dtype=np.int64)
            )
            steps += 1
        return {
            "steps": steps,
            "reward": reward,
            "terminated": terminated,
            "truncated": truncated,
            "done_reason": info.get("done_reason"),
            "events": info.get("events"),
        }
    finally:
        env.close()


def main() -> int:
    result = {
        "normal_episode": run_normal_episode(),
        "crash_recovery": run_crash_recovery_probe(),
        "boundary_terminal": run_boundary_terminal_probe(),
    }
    print(json.dumps(result, ensure_ascii=False, indent=2))
    normal = result["normal_episode"]
    recovery = result["crash_recovery"]
    boundary = result["boundary_terminal"]
    assert normal["truncated"] is True
    assert normal["done_reason"] == "max_steps"
    assert recovery["truncated"] is True
    assert recovery["child_exit_code"] is not None
    assert boundary["terminated"] is True
    assert boundary["truncated"] is False
    assert boundary["done_reason"] == "out_of_bounds"
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
