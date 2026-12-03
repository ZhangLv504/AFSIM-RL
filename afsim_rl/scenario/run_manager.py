"""Create isolated scenario and log directories for each episode."""

from __future__ import annotations

import json
import re
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

from afsim_rl.scenario.initial_conditions import (
    FIXED_PROFILE,
    SUPPORTED_INIT_PROFILES,
    render_initial_conditions,
    sample_initial_conditions,
)


@dataclass(frozen=True)
class EpisodeRun:
    directory: Path
    scenario_path: Path
    stdout_path: Path
    stderr_path: Path
    initial_conditions: dict[str, object] | None = None


class ScenarioRunManager:
    """Render one scenario file per episode.

    ``init_profile`` 为 ``"fixed"`` 时保留模板里的初始态势（旧行为）；其它取值按
    seed 确定性采样初始距离/方位/航向/高度/速度，并把采样结果写入
    ``<run_dir>/initial_conditions.json``，便于评估时按开局分层分析。
    """

    def __init__(
        self,
        project_root: Path,
        template_path: Path,
        run_root: Path | None = None,
        init_profile: str = FIXED_PROFILE,
    ) -> None:
        if init_profile not in SUPPORTED_INIT_PROFILES:
            raise ValueError(f"unsupported init profile {init_profile!r}; expected one of {SUPPORTED_INIT_PROFILES}")
        self.project_root = project_root.resolve()
        self.template_path = template_path.resolve()
        self.run_root = (run_root or self.project_root / "workspace" / "runs").resolve()
        self.init_profile = init_profile

    def create(
        self,
        seed: int,
        max_steps: int,
        step_interval: float,
        *,
        template_text: str | None = None,
    ) -> EpisodeRun:
        if max_steps <= 0:
            raise ValueError("max_steps must be positive")
        if step_interval <= 0:
            raise ValueError("step_interval must be positive")

        text = self.template_path.read_text(encoding="utf-8") if template_text is None else template_text
        # AFSIM 要求 random_seed > 0；调用方用 0 表示“未指定种子”。
        seed_value = max(1, int(seed))
        text, seed_count = re.subn(
            r"(?m)^\s*random_seed\s+\d+\s*$", f"random_seed {seed_value}", text, count=1
        )
        if seed_count != 1:
            raise ValueError(f"scenario template has no unique random_seed line: {self.template_path}")

        end_time = max_steps * step_interval + step_interval
        text, end_count = re.subn(
            r"(?m)^\s*end_time\s+[0-9.]+\s+sec\s*$", f"end_time {end_time:.3f} sec", text, count=1
        )
        if end_count != 1:
            raise ValueError(f"scenario template has no unique end_time line: {self.template_path}")

        initial_conditions: dict[str, object] | None = None
        if self.init_profile != FIXED_PROFILE:
            conditions = sample_initial_conditions(int(seed), self.init_profile)
            text = render_initial_conditions(text, conditions)
            initial_conditions = conditions.to_dict()

        self.run_root.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        run_dir = self.run_root / f"episode-{stamp}-{uuid.uuid4().hex[:8]}"
        run_dir.mkdir()

        scenario_path = run_dir / "scenario.txt"
        scenario_path.write_text(text, encoding="utf-8")
        if initial_conditions is not None:
            (run_dir / "initial_conditions.json").write_text(
                json.dumps(initial_conditions, ensure_ascii=False, indent=2), encoding="utf-8"
            )
        return EpisodeRun(
            directory=run_dir,
            scenario_path=scenario_path,
            stdout_path=run_dir / "mission.stdout.log",
            stderr_path=run_dir / "mission.stderr.log",
            initial_conditions=initial_conditions,
        )
