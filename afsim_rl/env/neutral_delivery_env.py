"""Gymnasium interface for the isolated AFSIM single-vehicle delivery task."""

from __future__ import annotations

import math
import os
import subprocess
from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from queue import Empty, Queue
from threading import Thread

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from afsim_rl.scenario.run_manager import EpisodeRun, ScenarioRunManager

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MISSION = PROJECT_ROOT / "afsim2.9en" / "swdev" / "src" / "build" / "Release" / "mission.exe"
DEFAULT_PLUGIN_DIR = PROJECT_ROOT / "workspace" / "neutral_delivery" / "plugin-build" / "Release"
SCENARIO = PROJECT_ROOT / "scenarios" / "neutral_delivery" / "delivery_route.txt"
STEP_SECONDS = 1.0
STOP_POSITION_M = 40.0
STOP_TOLERANCE_M = 1.0
REQUIRED_STOP_SECONDS = 2
ARRIVAL_TOLERANCE_M = 0.1
STATIONARY_TOLERANCE = 0.01
MIN_ROUTE_LENGTH_M = 60.0
MAX_ROUTE_LENGTH_M = 119.0
METERS_PER_LATITUDE_DEGREE = 111_120.0
DEFAULT_ROUTE_LENGTH_M = 111.12
DEFAULT_CRUISE_SPEED_MPS = 20.0
MAX_CRUISE_SPEED_MPS = 30.0


@dataclass(frozen=True)
class DeliveryCase:
    route_length_m: float | None = None
    stop_position_m: float = STOP_POSITION_M
    cruise_speed_mps: float = DEFAULT_CRUISE_SPEED_MPS
    bend_at_m: float | None = None
    second_stop_position_m: float | None = None

    @property
    def stop_positions_m(self) -> tuple[float, ...]:
        if self.second_stop_position_m is None:
            return (self.stop_position_m,)
        return self.stop_position_m, self.second_stop_position_m

    def __post_init__(self) -> None:
        length_m = DEFAULT_ROUTE_LENGTH_M if self.route_length_m is None else self.route_length_m
        if not MIN_ROUTE_LENGTH_M <= length_m <= MAX_ROUTE_LENGTH_M:
            raise ValueError(f"Neutral delivery route length must be within {MIN_ROUTE_LENGTH_M:g}–{MAX_ROUTE_LENGTH_M:g} m")
        if any(not STOP_TOLERANCE_M < position < length_m - STOP_TOLERANCE_M for position in self.stop_positions_m):
            raise ValueError("The delivery stop zone must be strictly inside the route")
        if (
            self.second_stop_position_m is not None
            and self.second_stop_position_m - self.stop_position_m <= 2 * STOP_TOLERANCE_M
        ):
            raise ValueError("The second stop zone must follow and must not overlap the first zone")
        if not 0 < self.cruise_speed_mps <= MAX_CRUISE_SPEED_MPS:
            raise ValueError(f"Neutral delivery cruise speed must be positive and at most {MAX_CRUISE_SPEED_MPS:g} m/s")
        if self.bend_at_m is not None and not 0 < self.bend_at_m < length_m:
            raise ValueError("The bend must be strictly inside the route")


def render_delivery_route(
    length_m: float | None, *, cruise_speed_mps: float = DEFAULT_CRUISE_SPEED_MPS, bend_at_m: float | None = None
) -> str:
    DeliveryCase(route_length_m=length_m, cruise_speed_mps=cruise_speed_mps, bend_at_m=bend_at_m)
    template = SCENARIO.read_text(encoding="utf-8")
    waypoint_speed = f" speed {DEFAULT_CRUISE_SPEED_MPS:g} m/s"
    if length_m is not None or bend_at_m is not None:
        endpoint = "position 39.001000n 1.000000e" + waypoint_speed
        if template.count(endpoint) != 1:
            raise ValueError(f"Expected one delivery endpoint in {SCENARIO}")
        length = DEFAULT_ROUTE_LENGTH_M if length_m is None else length_m
        if bend_at_m is None:
            latitude = 39.0 + length / METERS_PER_LATITUDE_DEGREE
            waypoints = f"position {latitude:.9f}n 1.000000e{waypoint_speed}"
        else:
            latitude = 39.0 + bend_at_m / METERS_PER_LATITUDE_DEGREE
            longitude = 1.0 + (length - bend_at_m) / (METERS_PER_LATITUDE_DEGREE * math.cos(math.radians(latitude)))
            waypoints = (
                f"position {latitude:.9f}n 1.000000e{waypoint_speed}\n"
                f"      position {latitude:.9f}n {longitude:.9f}e{waypoint_speed}"
            )
        template = template.replace(endpoint, waypoints)
    if cruise_speed_mps != DEFAULT_CRUISE_SPEED_MPS:
        waypoint_count = 2 if bend_at_m is None else 3
        if template.count(waypoint_speed) != waypoint_count:
            raise ValueError(f"Expected {waypoint_count} delivery waypoint speeds in {SCENARIO}")
        template = template.replace(waypoint_speed, f" speed {cruise_speed_mps:.9g} m/s")
    return template


class DeliveryAction(IntEnum):
    CONTINUE = 0
    HOLD = 1
    RESUME = 2


@dataclass(frozen=True)
class _Frame:
    time: float
    position: float
    speed: float
    remaining: float
    holding: bool


class _DeliveryMission:
    """Own one local mission process and its line-based step exchange."""

    def __init__(
        self,
        mission: Path,
        plugin_dir: Path,
        run: EpisodeRun,
        timeout: float,
        observe_process: Callable[[subprocess.Popen[str]], None] | None,
    ):
        self._run = run
        self._timeout = timeout
        self._incoming: Queue[str | None] = Queue()
        with run.stderr_path.open("w", encoding="utf-8") as stderr:
            self._process = subprocess.Popen(
                [str(mission), "-es", str(run.scenario_path)],
                cwd=run.directory,
                env={**os.environ, "WSF_PLUGIN_PATH": str(plugin_dir)},
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=stderr,
                encoding="utf-8",
                errors="replace",
            )
        self._reader = Thread(target=self._read_stdout, name="neutral-delivery-stdout", daemon=True)
        self._reader.start()
        if observe_process is not None:
            try:
                observe_process(self._process)
            except BaseException:
                self.close()
                raise

    def _read_stdout(self) -> None:
        assert self._process.stdout is not None
        try:
            with self._process.stdout as stdout, self._run.stdout_path.open("w", encoding="utf-8") as log:
                for line in stdout:
                    log.write(line)
                    if line.startswith("NEUTRAL_DELIVERY "):
                        log.flush()
                        self._incoming.put(line.rstrip())
        finally:
            self._incoming.put(None)

    def _error(self, message: str) -> RuntimeError:
        return RuntimeError(f"{message}. Mission logs: {self._run.directory}")

    def read_frame(self, step: int) -> _Frame:
        try:
            line = self._incoming.get(timeout=self._timeout)
        except Empty as error:
            raise self._error(f"Timed out waiting for delivery step {step}") from error
        if line is None:
            raise self._error(f"Mission ended before delivery step {step}")
        if line.startswith("NEUTRAL_DELIVERY error "):
            raise self._error(line.removeprefix("NEUTRAL_DELIVERY error "))

        try:
            _, kind, time, position, speed, remaining, holding = line.split()
            values = tuple(float(item) for item in (time, position, speed, remaining))
            if (
                kind != "state"
                or values[0] != step * STEP_SECONDS
                or not all(math.isfinite(value) and value >= 0 for value in values)
                or holding not in {"0", "1"}
            ):
                raise ValueError("unexpected observation")
        except ValueError as error:
            raise self._error(f"Invalid delivery frame {line!r}") from error
        return _Frame(*values, holding == "1")

    def step(self, action: DeliveryAction, step: int) -> _Frame:
        assert self._process.stdin is not None
        try:
            self._process.stdin.write(f"{action.name}\n")
            self._process.stdin.flush()
        except OSError as error:
            raise self._error(f"Could not send delivery action {action.name}") from error
        return self.read_frame(step)

    def close(self) -> None:
        assert self._process.stdin is not None
        try:
            self._process.stdin.close()
        except OSError:
            pass
        try:
            self._process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self._process.kill()
            self._process.wait()
        self._reader.join()


class AfsimNeutralDeliveryEnv(gym.Env[np.ndarray, int]):
    """Complete each required two-second stop in order before reaching the endpoint.

    Observation columns are position along the route in meters, speed in meters
    per second, remaining distance in meters, holding flag, and verified stop seconds.
    Two-stop cases append the number of completed stops to the observation.
    HOLD persists until RESUME. CONTINUE leaves the current motion state in place.
    """

    observation_fields = ("position_m", "speed_mps", "remaining_m", "holding", "stop_seconds")

    def __init__(
        self,
        *,
        mission: Path = DEFAULT_MISSION,
        plugin_dir: Path = DEFAULT_PLUGIN_DIR,
        run_root: Path | None = None,
        route_length_m: float | None = None,
        stop_position_m: float = STOP_POSITION_M,
        cruise_speed_mps: float = DEFAULT_CRUISE_SPEED_MPS,
        bend_at_m: float | None = None,
        second_stop_position_m: float | None = None,
        max_steps: int = 30,
        timeout: float = 10,
        observe_process: Callable[[subprocess.Popen[str]], None] | None = None,
    ) -> None:
        if not isinstance(max_steps, int) or max_steps < 1:
            raise ValueError("max_steps must be a positive integer")
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be positive and finite")
        self._default_case = DeliveryCase(
            route_length_m, stop_position_m, cruise_speed_mps, bend_at_m, second_stop_position_m
        )
        self._case = self._default_case
        self.action_space = spaces.Discrete(len(DeliveryAction))
        high = [120, MAX_CRUISE_SPEED_MPS, 120, 1, REQUIRED_STOP_SECONDS]
        if second_stop_position_m is not None:
            self.observation_fields = (*self.observation_fields, "stops_completed")
            high.append(2)
        self.observation_space = spaces.Box(
            low=np.zeros(len(high), dtype=np.float32), high=np.array(high, dtype=np.float32)
        )
        self.last_run: EpisodeRun | None = None
        self._mission_path = mission.resolve()
        self._plugin_dir = plugin_dir.resolve()
        self._route_templates: dict[tuple[float | None, float, float | None], str] = {}
        self._runs = ScenarioRunManager(
            PROJECT_ROOT, SCENARIO, run_root or PROJECT_ROOT / "workspace" / "neutral_delivery" / "runs"
        )
        self._max_steps = max_steps
        self._timeout = timeout
        self._observe_process = observe_process
        self._mission: _DeliveryMission | None = None
        self._frame: _Frame | None = None

    @property
    def stop_position_m(self) -> float:
        return self._case.stop_position_m

    @property
    def cruise_speed_mps(self) -> float:
        return self._case.cruise_speed_mps

    @property
    def bend_at_m(self) -> float | None:
        return self._case.bend_at_m

    @property
    def delivery_case(self) -> DeliveryCase:
        return self._case

    def reset(
        self, *, seed: int | None = None, options: dict | None = None
    ) -> tuple[np.ndarray, dict]:
        case = (options or {}).get("delivery_case", self._default_case)
        if not isinstance(case, DeliveryCase):
            raise ValueError("reset option delivery_case must be a DeliveryCase")
        if len(case.stop_positions_m) != len(self._default_case.stop_positions_m):
            raise ValueError("reset option delivery_case must preserve the number of stops")
        super().reset(seed=seed)
        self.close()
        if not self._mission_path.is_file():
            raise FileNotFoundError(f"AFSIM SDK mission executable is missing: {self._mission_path}")
        if not (self._plugin_dir / "wsf_neutral_delivery.dll").is_file():
            raise FileNotFoundError(f"Build the neutral delivery plugin in {self._plugin_dir}")

        self._engine_seed = int(self.np_random.integers(1, 2**31 - 1))
        self._step = 0
        self._stop_seconds = 0
        self._stops_completed = 0
        self._case = case
        template_text = None
        key = case.route_length_m, case.cruise_speed_mps, case.bend_at_m
        if key != (None, DEFAULT_CRUISE_SPEED_MPS, None):
            if key not in self._route_templates:
                self._route_templates[key] = render_delivery_route(
                    case.route_length_m, cruise_speed_mps=case.cruise_speed_mps, bend_at_m=case.bend_at_m
                )
            template_text = self._route_templates[key]
        self.last_run = self._runs.create(
            self._engine_seed, self._max_steps, STEP_SECONDS, template_text=template_text
        )
        try:
            self._mission = _DeliveryMission(
                self._mission_path, self._plugin_dir, self.last_run, self._timeout, self._observe_process
            )
            self._frame = self._mission.read_frame(self._step)
            return self._observation(self._frame), self._info(self._frame)
        except BaseException:
            self.close()
            raise

    def step(self, action: int) -> tuple[np.ndarray, float, bool, bool, dict]:
        if self._mission is None or self._frame is None:
            raise gym.error.ResetNeeded("Call reset() before stepping a delivery episode")
        if not self.action_space.contains(action):
            raise ValueError(f"Invalid delivery action: {action!r}")

        self._step += 1
        try:
            frame = self._mission.step(DeliveryAction(int(action)), self._step)
            self._update_stops(frame, self._frame)
            self._frame = frame
            observation = self._observation(frame)
        except BaseException:
            self.close()
            raise

        terminated = frame.remaining <= ARRIVAL_TOLERANCE_M
        truncated = self._step == self._max_steps and not terminated
        info = self._info(frame)
        reward = 0.0
        if terminated or truncated:
            reward = 1.0 if info["delivery_complete"] else -1.0
            self.close()
        return observation, reward, terminated, truncated, info

    def _update_stops(self, frame: _Frame, previous: _Frame) -> None:
        stops = self._case.stop_positions_m
        if self._stops_completed == len(stops):
            return
        if self._stop_seconds == REQUIRED_STOP_SECONDS:
            if not frame.holding and frame.position > stops[self._stops_completed - 1] + STOP_TOLERANCE_M:
                self._stop_seconds = 0
            return

        stationary_at_stop = (
            frame.holding
            and frame.speed <= STATIONARY_TOLERANCE
            and abs(frame.position - previous.position) <= STATIONARY_TOLERANCE
            and abs(frame.position - stops[self._stops_completed]) <= STOP_TOLERANCE_M
        )
        self._stop_seconds = self._stop_seconds + 1 if stationary_at_stop else 0
        if self._stop_seconds == REQUIRED_STOP_SECONDS:
            self._stops_completed += 1

    def _observation(self, frame: _Frame) -> np.ndarray:
        values = [frame.position, frame.speed, frame.remaining, frame.holding, self._stop_seconds]
        if self._case.second_stop_position_m is not None:
            values.append(self._stops_completed)
        observation = np.array(values, dtype=np.float32)
        if not self.observation_space.contains(observation):
            raise RuntimeError(f"Delivery observation is outside the fixture bounds: {observation}")
        return observation

    def _info(self, frame: _Frame) -> dict:
        return {
            "simulation_seconds": frame.time,
            "engine_seed": self._engine_seed,
            "delivery_complete": frame.remaining <= ARRIVAL_TOLERANCE_M
            and self._stops_completed == len(self._case.stop_positions_m),
        }

    def close(self) -> None:
        if self._mission is not None:
            self._mission.close()
            self._mission = None
        self._frame = None
