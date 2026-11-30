"""Create isolated scenario and log directories for each episode."""

from __future__ import annotations

import re
import time
import uuid
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class EpisodeRun:
    directory: Path
    scenario_path: Path
    stdout_path: Path
    stderr_path: Path


class ScenarioRunManager:
    def __init__(self, project_root: Path, template_path: Path, run_root: Path | None = None) -> None:
        self.project_root = project_root.resolve()
        self.template_path = template_path.resolve()
        self.run_root = (run_root or self.project_root / "workspace" / "runs").resolve()

    def create(self, seed: int, max_steps: int, step_interval: float) -> EpisodeRun:
        if max_steps <= 0:
            raise ValueError("max_steps must be positive")
        if step_interval <= 0:
            raise ValueError("step_interval must be positive")

        self.run_root.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        run_dir = self.run_root / f"episode-{stamp}-{uuid.uuid4().hex[:8]}"
        run_dir.mkdir()

        text = self.template_path.read_text(encoding="utf-8")
        # AFSIM 要求 random_seed > 0；调用方用 0 表示“未指定种子”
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

        scenario_path = run_dir / "scenario.txt"
        scenario_path.write_text(text, encoding="utf-8")
        return EpisodeRun(
            directory=run_dir,
            scenario_path=scenario_path,
            stdout_path=run_dir / "mission.stdout.log",
            stderr_path=run_dir / "mission.stderr.log",
        )
