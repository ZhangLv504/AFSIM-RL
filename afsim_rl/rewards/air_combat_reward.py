"""按设计文档 §6 实现的 1v1 空战奖励（终局 + PBRS + 弹药/时间成本）。

奖励结构::

    r_t = r_terminal + (γ·Φ(s_{t+1}) − Φ(s_t)) − c_ammo·fired_t − c_step

- `terminated=True`（胜负/坠毁/越界）时强置 Φ(s_next)=0；
- 正常时间截断由 `time_up=True` 传入，追加 `-15` 边界罚分并标记 `outcome="time_up"`；
- 势函数 `Φ = 2.5·track_quality + 1.5·angle_advantage + 1.0·energy_advantage`，
  裁剪到 `|Φ| <= 5`，避免 shaping 压过终局 ±100。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

GAMMA = 0.99
C_AMMO = 0.5
C_MISS = 0.5
C_STEP = 0.005
C_TIME_UP = 15.0
PHI_LIMIT = 5.0
CONE_HALF_ANGLE = 50.0 * math.pi / 180.0


@dataclass(frozen=True)
class RewardResult:
    total: float
    components: dict[str, float]
    terminated: bool
    outcome: str | None


class AirCombatReward:
    """有状态的奖励器：内部保存上一步势函数，供 PBRS 差分使用。"""

    def __init__(self, ownship: str, opponent: str) -> None:
        self.ownship = ownship
        self.opponent = opponent
        self._last_phi = 0.0

    def reset(self) -> None:
        """在新 episode 开始时清空势函数状态。"""
        self._last_phi = 0.0

    @staticmethod
    def potential(observation: Sequence[float]) -> float:
        """按设计文档 §6.2 计算有界势函数 Φ(s)。"""
        has_track = len(observation) > 14 and observation[14] > 0.5
        if not has_track:
            return 0.0

        range_norm = min(1.0, max(0.0, float(observation[15])))
        ata = math.atan2(float(observation[16]), float(observation[17]))
        abs_ata = abs(ata)
        if abs_ata <= CONE_HALF_ANGLE:
            g_cone = 1.0
        else:
            g_cone = max(0.0, 1.0 - (abs_ata - CONE_HALF_ANGLE) / (math.pi - CONE_HALF_ANGLE))

        track_quality = (1.0 - range_norm) * (0.5 + 0.5 * g_cone)
        angle_advantage = g_cone
        energy_advantage = max(
            -0.5, min(0.5, (float(observation[2]) + float(observation[3])) / 2.0 - 0.5)
        )
        phi = (2.5 * track_quality) + (1.5 * angle_advantage) + (1.0 * energy_advantage)
        return max(-PHI_LIMIT, min(PHI_LIMIT, phi))

    def calculate(
        self,
        observation: Sequence[float],
        events: Sequence[str],
        time_up: bool = False,
    ) -> RewardResult:
        """计算单步奖励。

        Args:
            observation: 36 维观测（与 ``protocol/obs_action_spec.json`` 对齐）。
            events: 本步原子事件，格式 ``时间|类型|详情``。
            time_up: 是否因达到最大步数而截断；为真时追加 ``-15`` 并标记 ``time_up``。

        Returns:
            单步奖励结果，``components`` 记录 terminal/shaping/ammo/step 分解。
        """
        components = {
            "terminal": 0.0,
            "shaping": 0.0,
            "ammo": 0.0,
            "step": -C_STEP,
        }
        terminated = False
        outcome: str | None = None

        for event in events:
            parts = event.split("|", 2)
            if len(parts) != 3:
                continue
            _, event_type, detail = parts
            if event_type == "FIRE" and detail.startswith(f"{self.ownship}_"):
                components["ammo"] -= C_AMMO
            elif event_type == "WEAPON_HIT" and detail.startswith(f"{self.ownship}_"):
                components["terminal"] += 5.0
            elif event_type == "WEAPON_MISSED" and detail.startswith(f"{self.ownship}_"):
                components["ammo"] -= C_MISS
            elif event_type in ("ENEMY_KILLED", "KILL") and detail == self.opponent:
                components["terminal"] += 100.0
                terminated = True
                outcome = "win"
            elif event_type in ("OWN_KILLED", "KILL") and detail == self.ownship:
                components["terminal"] -= 100.0
                terminated = True
                outcome = "loss"
            elif event_type in ("CRASHED", "OUT_OF_BOUNDS") and detail == self.ownship:
                components["terminal"] -= 100.0
                terminated = True
                outcome = event_type.lower()

        phi_next = 0.0 if terminated else self.potential(observation)
        components["shaping"] = (GAMMA * phi_next) - self._last_phi
        self._last_phi = 0.0 if terminated else phi_next

        if time_up and not terminated:
            components["terminal"] -= C_TIME_UP
            outcome = "time_up"

        total = sum(components.values())
        return RewardResult(total, components, terminated, outcome)
