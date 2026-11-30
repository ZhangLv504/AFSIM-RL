"""Gymnasium wrapper around the synchronous AFSIM C++ bridge."""

from __future__ import annotations

import os
import socket
import subprocess
from pathlib import Path
from typing import Any, Sequence

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from afsim_rl.protocol import (
    ProtocolError,
    encode_multidiscrete_action,
    load_spec,
    project_action_to_mask,
    recv_frame,
    send_frame,
    validate_hello,
)
from afsim_rl.rewards import AirCombatReward
from afsim_rl.scenario import EpisodeRun, ScenarioRunManager


class AfsimAirCombatEnv(gym.Env[np.ndarray, np.ndarray]):
    """Single-agent 1v1 environment using one blocking TCP exchange per step."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        project_root: str | Path | None = None,
        scenario_path: str | Path | None = None,
        run_root: str | Path | None = None,
        max_steps: int = 300,
        step_interval: float = 1.0,
        startup_timeout: float = 10.0,
        step_timeout: float = 10.0,
        init_profile: str = "fixed",
    ) -> None:
        """
        Args:
            init_profile: 初始态势采样档位。``"fixed"`` 保留模板开局（旧行为）；
                ``"design"`` 按设计文档 §14.2 由 seed 确定性采样距离/方位/航向/高度/速度。
                采样结果只出现在 ``reset`` 的 ``info["initial_conditions"]``，不进入观测。
        """
        super().__init__()
        inferred_root = Path(__file__).resolve().parents[2]
        self.project_root = Path(project_root or inferred_root).resolve()
        self.mission_path = (
            self.project_root / "afsim2.9en" / "swdev" / "src" / "build" / "Release" / "mission.exe"
        )
        self.spec_path = self.project_root / "protocol" / "obs_action_spec.json"
        self.scenario_path = Path(
            scenario_path or self.project_root / "scenarios" / "air_to_air_1v1" / "probe_1v1_engage.txt"
        ).resolve()
        self.contract = load_spec(self.spec_path)
        self.max_steps = int(max_steps)
        self.step_interval = float(step_interval)
        self.startup_timeout = float(startup_timeout)
        self.step_timeout = float(step_timeout)

        if not self.mission_path.is_file():
            raise FileNotFoundError(self.mission_path)
        if not self.scenario_path.is_file():
            raise FileNotFoundError(self.scenario_path)

        obs_dim = int(self.contract["observation"]["dim"])
        self.observation_space = spaces.Box(low=-1.0, high=1.0, shape=(obs_dim,), dtype=np.float32)
        self.action_space = spaces.MultiDiscrete(np.asarray([5, 3, 3, 2, 2], dtype=np.int64))
        resolved_run_root = Path(run_root).resolve() if run_root is not None else None
        self.init_profile = str(init_profile)
        self.run_manager = ScenarioRunManager(
            self.project_root, self.scenario_path, resolved_run_root, init_profile=self.init_profile
        )

        self._server: socket.socket | None = None
        self._connection: socket.socket | None = None
        self._process: subprocess.Popen[bytes] | None = None
        self._stdout: Any = None
        self._stderr: Any = None
        self._run: EpisodeRun | None = None
        self._current_message: dict[str, Any] | None = None
        self._last_observation = np.zeros(obs_dim, dtype=np.float32)
        self._reward: AirCombatReward | None = None
        self._active = False

    @property
    def run_directory(self) -> Path | None:
        return self._run.directory if self._run is not None else None

    def action_masks(self) -> np.ndarray:
        if self._current_message is None:
            return np.ones(self.contract["action_mask"]["dim"], dtype=bool)
        return np.asarray(self._current_message["action_mask"], dtype=bool)

    def reset(
        self, *, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        del options
        self._cleanup(send_terminate=True)
        episode_seed = int(seed if seed is not None else self.np_random.integers(0, 2**31 - 1))
        self._run = self.run_manager.create(episode_seed, self.max_steps, self.step_interval)

        try:
            self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._server.bind(("127.0.0.1", 0))
            self._server.listen(1)
            self._server.settimeout(self.startup_timeout)
            port = int(self._server.getsockname()[1])

            child_env = os.environ.copy()
            child_env.pop("WSF_PLUGIN_PATH", None)
            child_env.update(
                {
                    "WSF_RL_HOST": "127.0.0.1",
                    "WSF_RL_PORT": str(port),
                    "WSF_RL_STEP": str(self.step_interval),
                    "WSF_RL_MAX_STEPS": str(self.max_steps),
                    "WSF_RL_TERMINATE": "1",
                }
            )
            self._stdout = self._run.stdout_path.open("wb")
            self._stderr = self._run.stderr_path.open("wb")
            creation_flags = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
            self._process = subprocess.Popen(
                [str(self.mission_path), "-es", str(self._run.scenario_path)],
                cwd=self.mission_path.parent,
                env=child_env,
                stdout=self._stdout,
                stderr=self._stderr,
                creationflags=creation_flags,
            )

            self._connection, _ = self._server.accept()
            self._connection.settimeout(self.step_timeout)
            self._connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            hello = recv_frame(self._connection)
            validate_hello(hello, self.contract)
            send_frame(self._connection, {"type": "HELLO_ACK", "ok": True})
            self._reward = AirCombatReward(
                ownship=str(hello["controlled_platform"]), opponent=str(hello["target_platform"])
            )
            self._current_message = self._recv_observation(previous_step=None)
            self._last_observation = np.asarray(self._current_message["obs"], dtype=np.float32)
            self._active = True
            return self._last_observation.copy(), self._info(self._current_message, episode_seed)
        except Exception:
            self._cleanup(send_terminate=False)
            raise

    def step(self, action: Sequence[int] | np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        if not self._active or self._connection is None or self._current_message is None or self._reward is None:
            raise RuntimeError("reset() must complete before step()")

        encoded = encode_multidiscrete_action(action)
        mask = self._current_message["action_mask"]
        encoded, action_projected = project_action_to_mask(encoded, mask)

        current_step = int(self._current_message["step_idx"])
        try:
            send_frame(
                self._connection,
                {"type": "ACT", "step_idx": current_step, "cmd": "STEP", "action": encoded},
            )
            next_message = self._recv_observation(previous_step=current_step)
        except (OSError, ProtocolError, TimeoutError) as exc:
            info = {
                "error": f"{type(exc).__name__}: {exc}",
                "run_directory": str(self.run_directory),
                "reward_components": {},
            }
            self._cleanup(send_terminate=False)
            return self._last_observation.copy(), 0.0, False, True, info

        observation = np.asarray(next_message["obs"], dtype=np.float32)
        engine_done = bool(next_message.get("done", False))
        reward_result = self._reward.calculate(
            observation, next_message.get("events", []), time_up=engine_done
        )
        terminated = reward_result.terminated
        truncated = engine_done and not terminated
        done_reason = str(next_message.get("done_reason", ""))

        self._current_message = next_message
        self._last_observation = observation
        info = self._info(next_message, seed=None)
        info.update(
            {
                "reward_components": reward_result.components,
                "outcome": reward_result.outcome,
                "done_reason": done_reason,
                "action_projected": action_projected,
            }
        )

        if terminated or truncated:
            self._cleanup(send_terminate=True)
        return observation.copy(), reward_result.total, terminated, truncated, info

    def close(self) -> None:
        self._cleanup(send_terminate=True)

    def _recv_observation(self, previous_step: int | None) -> dict[str, Any]:
        if self._connection is None:
            raise ProtocolError("no active plugin connection")
        message = recv_frame(self._connection)
        if message.get("type") != "OBS":
            raise ProtocolError(f"expected OBS, got {message.get('type')!r}")
        obs = message.get("obs")
        mask = message.get("action_mask")
        if not isinstance(obs, list) or len(obs) != self.contract["observation"]["dim"]:
            raise ProtocolError("OBS has an invalid observation vector")
        if not isinstance(mask, list) or len(mask) != self.contract["action_mask"]["dim"]:
            raise ProtocolError("OBS has an invalid action mask")
        if any(value not in (0, 1) for value in mask):
            raise ProtocolError("action mask must contain only 0/1")
        step_idx = int(message.get("step_idx", -1))
        if previous_step is not None and step_idx != previous_step + 1:
            raise ProtocolError(f"OBS step_idx jumped from {previous_step} to {step_idx}")
        return message

    def _info(self, message: dict[str, Any], seed: int | None) -> dict[str, Any]:
        info: dict[str, Any] = {
            "step_idx": int(message["step_idx"]),
            "sim_time": float(message["sim_time"]),
            "action_mask": np.asarray(message["action_mask"], dtype=np.int8),
            "events": list(message.get("events", [])),
        }
        if seed is not None:
            info["seed"] = seed
            if self._run is not None and self._run.initial_conditions is not None:
                info["initial_conditions"] = self._run.initial_conditions
        return info

    def _cleanup(self, send_terminate: bool) -> None:
        if send_terminate and self._connection is not None and self._current_message is not None:
            try:
                send_frame(
                    self._connection,
                    {
                        "type": "ACT",
                        "step_idx": int(self._current_message["step_idx"]),
                        "cmd": "TERMINATE",
                    },
                )
            except OSError:
                pass

        for sock in (self._connection, self._server):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        self._connection = None
        self._server = None

        if self._process is not None:
            try:
                self._process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self._process.terminate()
                try:
                    self._process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self._process.kill()
                    self._process.wait(timeout=2.0)
        self._process = None

        for stream_name in ("_stdout", "_stderr"):
            stream = getattr(self, stream_name)
            if stream is not None:
                stream.close()
                setattr(self, stream_name, None)

        self._current_message = None
        self._reward = None
        self._active = False
