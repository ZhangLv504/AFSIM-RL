"""Small, auditable M1 reward made from atomic bridge events."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class RewardResult:
    total: float
    components: dict[str, float]
    terminated: bool
    outcome: str | None


class AirCombatReward:
    def __init__(self, ownship: str, opponent: str) -> None:
        self.ownship = ownship
        self.opponent = opponent

    def calculate(self, observation: Sequence[float], events: Sequence[str]) -> RewardResult:
        components = {
            "terminal": 0.0,
            "track": 0.05 if len(observation) > 14 and observation[14] > 0.5 else 0.0,
            "ammo": 0.0,
            "step": -0.01,
        }
        terminated = False
        outcome: str | None = None

        for event in events:
            parts = event.split("|", 2)
            if len(parts) != 3:
                continue
            _, event_type, detail = parts
            if event_type == "FIRE" and detail.startswith(f"{self.ownship}_"):
                components["ammo"] -= 0.2
            elif event_type == "WEAPON_HIT" and detail.startswith(f"{self.ownship}_"):
                components["terminal"] += 5.0
            elif event_type == "WEAPON_MISSED" and detail.startswith(f"{self.ownship}_"):
                components["ammo"] -= 0.5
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

        return RewardResult(sum(components.values()), components, terminated, outcome)
