"""M1 stability and deterministic-replay acceptance test."""

from __future__ import annotations

import csv
import hashlib
import io
import json
import struct
import subprocess

import numpy as np

from afsim_rl import AfsimAirCombatEnv


def mission_process_count() -> int:
    result = subprocess.run(
        ["tasklist", "/FI", "IMAGENAME eq mission.exe", "/FO", "CSV", "/NH"],
        check=False,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    rows = csv.reader(io.StringIO(result.stdout))
    return sum(1 for row in rows if row and row[0].lower() == "mission.exe")


def run_stability() -> dict[str, int]:
    episodes = 25
    steps_per_episode = 40
    total_steps = 0
    env = AfsimAirCombatEnv(max_steps=steps_per_episode + 1)
    try:
        for episode in range(episodes):
            _, _ = env.reset(seed=10000 + episode)
            terminated = False
            truncated = False
            episode_steps = 0
            while not (terminated or truncated):
                _, _, terminated, truncated, _ = env.step(
                    np.asarray([2, 1, 1, 1, 0], dtype=np.int64)
                )
                episode_steps += 1
            if terminated or not truncated or episode_steps != steps_per_episode:
                raise AssertionError(
                    f"episode {episode} ended unexpectedly: steps={episode_steps}, "
                    f"terminated={terminated}, truncated={truncated}"
                )
            if env._process is not None:
                raise AssertionError(f"episode {episode} left a child-process handle")
            total_steps += episode_steps
    finally:
        env.close()
    return {"episodes": episodes, "steps": total_steps}


def replay_digest(seed: int) -> str:
    env = AfsimAirCombatEnv(max_steps=16)
    digest = hashlib.sha256()
    try:
        observation, info = env.reset(seed=seed)
        digest.update(observation.tobytes())
        digest.update(np.asarray(info["action_mask"], dtype=np.int8).tobytes())
        terminated = False
        truncated = False
        step = 0
        while not (terminated or truncated):
            fire = 1 if step in (3, 8, 13) else 0
            observation, reward, terminated, truncated, info = env.step(
                np.asarray([2, 1, 1, 1, fire], dtype=np.int64)
            )
            digest.update(observation.tobytes())
            digest.update(struct.pack(">d??", reward, terminated, truncated))
            digest.update(np.asarray(info["action_mask"], dtype=np.int8).tobytes())
            digest.update(json.dumps(info["events"], separators=(",", ":")).encode("utf-8"))
            step += 1
    finally:
        env.close()
    return digest.hexdigest()


def main() -> int:
    before = mission_process_count()
    stability = run_stability()
    digests = [replay_digest(20261130) for _ in range(3)]
    after = mission_process_count()
    result = {
        "stability": stability,
        "replay_sha256": digests,
        "replay_identical": len(set(digests)) == 1,
        "mission_processes_before": before,
        "mission_processes_after": after,
    }
    print(json.dumps(result, ensure_ascii=False, indent=2))
    assert stability["steps"] == 1000
    assert result["replay_identical"] is True
    assert after == before
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
