"""环境工厂：把一个场景模板加工成指定对手档位，并产出可并行采样的工厂函数。

场景模板是单一事实源；对手档位通过替换 `opponent_mode` 行生成变体，
写入 `workspace/scenarios/`，避免为每个档位维护一份重复的场景文件。
"""

from __future__ import annotations

import re
from pathlib import Path

from afsim_rl import AfsimAirCombatEnv

PROJECT_ROOT = Path(__file__).resolve().parents[2]
TEMPLATE_PATH = PROJECT_ROOT / "scenarios" / "air_to_air_1v1" / "duel_1v1.txt"
VARIANT_DIR = PROJECT_ROOT / "workspace" / "scenarios"

SUPPORTED_OPPONENTS = ("l0", "l1", "l2")


def prepare_scenario(opponent: str) -> Path:
    """按对手档位生成场景变体并返回路径。

    Args:
        opponent: 对手档位，``l0`` 表示不启用追踪/规避（只按距离发射或不发射），
            ``l1`` 为追踪迎头，``l2`` 为追踪 + 导弹规避。

    Returns:
        生成后的场景文件路径（位于 ``workspace/scenarios/``）。
    """
    if opponent not in SUPPORTED_OPPONENTS:
        raise ValueError(f"unsupported opponent level: {opponent!r}")

    text = TEMPLATE_PATH.read_text(encoding="utf-8")
    text, mode_count = re.subn(
        r"(?m)^\s*opponent_mode\s+\S+\s*$",
        f"   opponent_mode       {opponent}",
        text,
        count=1,
    )
    if mode_count != 1:
        raise ValueError(f"scenario template has no unique opponent_mode line: {TEMPLATE_PATH}")

    VARIANT_DIR.mkdir(parents=True, exist_ok=True)
    variant_path = VARIANT_DIR / f"duel_1v1_{opponent}.txt"
    variant_path.write_text(text, encoding="utf-8")
    return variant_path


DEFAULT_INIT_PROFILE = "design"
"""训练/评估默认按 seed 随机化初始态势；``fixed`` 仅用于复现旧的固定开局实验。"""


def make_env(scenario_path: Path, max_steps: int, seed: int, init_profile: str = DEFAULT_INIT_PROFILE):
    """返回可被 ``SubprocVecEnv`` 序列化的环境工厂。

    Args:
        scenario_path: ``prepare_scenario`` 产出的场景路径。
        max_steps: 单局最大决策步数。
        seed: 该 worker 的固定种子。
        init_profile: 初始态势采样档位（见 ``afsim_rl.scenario.initial_conditions``）。

    Returns:
        无参工厂，调用后返回已完成 ``reset`` 的环境。
    """

    def _init() -> AfsimAirCombatEnv:
        env = AfsimAirCombatEnv(scenario_path=scenario_path, max_steps=max_steps, init_profile=init_profile)
        env.reset(seed=seed)
        return env

    return _init
