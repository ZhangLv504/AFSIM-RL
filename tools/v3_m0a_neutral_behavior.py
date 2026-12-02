"""验证隔离无武装场景中的继续行驶、定点停留和到期恢复。"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from tempfile import mkdtemp
from typing import Any

from tools.v3_m0a_spike1 import parse_records, run_mission


CASES = ("CONTINUE", "HOLD")
PAUSE_TIME = 10
RESUME_TIME = 30
SAMPLE_TIMES = (PAUSE_TIME, 10.1, 11, 18, 24, 29.9, 30.1, 31, 38)
# Compare positions after equal amounts of movement from the split point.
RESUME_REFERENCE_TIMES = ((30.1, 10.1), (31, 11), (38, 18))
POSITION_TOLERANCE_DEG = 1e-7
SPEED_TOLERANCE_MPS = 0.01
CRUISE_SPEED_MPS = 20.0


def same_position(first: dict[str, Any], second: dict[str, Any]) -> bool:
    return all(
        abs(first[axis] - second[axis]) <= POSITION_TOLERANCE_DEG
        for axis in ("north_deg", "east_deg")
    )


def check_records(records: list[dict[str, Any]]) -> dict[str, bool]:
    choices = [
        (entry.get("t"), entry.get("case"), entry.get("behavior"))
        for entry in records
        if entry.get("event") == "choice"
    ]
    samples = [entry for entry in records if entry.get("event") == "sample"]
    by_time_and_case = {(entry.get("t"), entry.get("case")): entry for entry in samples}
    expected_keys = {(time, case) for time in SAMPLE_TIMES for case in CASES}
    samples_complete = (
        len(samples) == len(expected_keys)
        and by_time_and_case.keys() == expected_keys
        and all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for entry in samples
            for value in (entry.get("north_deg"), entry.get("east_deg"), entry.get("speed_mps"))
        )
    )

    checks = {
        "expected_behavior_choices": choices == [(PAUSE_TIME, "CONTINUE", "continue"), (PAUSE_TIME, "HOLD", "hold")],
        "samples_complete": samples_complete,
        "initial_states_match": False,
        "continue_moves_along_route": False,
        "hold_stays_at_start_of_pause": False,
        "resume_restores_cruise_speed": False,
        "resume_matches_reference_route": False,
        "two_waypoint_routes_active": False,
    }
    if not samples_complete:
        return checks

    moving = [by_time_and_case[time, "CONTINUE"] for time in SAMPLE_TIMES]
    hold_start = by_time_and_case[PAUSE_TIME, "HOLD"]
    hold_window = [by_time_and_case[time, "HOLD"] for time in SAMPLE_TIMES if PAUSE_TIME < time < RESUME_TIME]
    resumed = [by_time_and_case[time, "HOLD"] for time in SAMPLE_TIMES if time > RESUME_TIME]

    checks["initial_states_match"] = (
        same_position(moving[0], hold_start)
        and all(
            abs(sample["speed_mps"] - CRUISE_SPEED_MPS) <= SPEED_TOLERANCE_MPS
            for sample in (moving[0], hold_start)
        )
    )
    checks["continue_moves_along_route"] = (
        all(abs(sample["speed_mps"] - CRUISE_SPEED_MPS) <= SPEED_TOLERANCE_MPS for sample in moving[1:])
        and all(abs(sample["east_deg"] - moving[0]["east_deg"]) <= POSITION_TOLERANCE_DEG for sample in moving[1:])
        and all(
            after["north_deg"] - before["north_deg"] > POSITION_TOLERANCE_DEG
            for before, after in zip(moving, moving[1:])
        )
    )
    checks["hold_stays_at_start_of_pause"] = all(
        abs(sample["speed_mps"]) <= SPEED_TOLERANCE_MPS and same_position(sample, hold_start)
        for sample in hold_window
    )
    checks["resume_restores_cruise_speed"] = all(
        abs(sample["speed_mps"] - CRUISE_SPEED_MPS) <= SPEED_TOLERANCE_MPS for sample in resumed
    )
    checks["resume_matches_reference_route"] = all(
        same_position(by_time_and_case[resumed_time, "HOLD"], by_time_and_case[reference_time, "CONTINUE"])
        for resumed_time, reference_time in RESUME_REFERENCE_TIMES
    )
    checks["two_waypoint_routes_active"] = all(
        sample.get("route_size") == 2 and sample.get("extrapolating") == 0 for sample in samples
    )
    return checks


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, default=root / "afsim2.9en" / "bin" / "mission.exe")
    parser.add_argument("--out-dir", type=Path, default=root / "workspace" / "v3_m0a" / "neutral-behavior")
    parser.add_argument("--out", type=Path, help="指定摘要 JSON 的输出位置")
    args = parser.parse_args()

    scenario = root / "scenarios" / "joint_air_ground" / "m0a_neutral_continue_hold.txt"
    output = args.out_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    run_dir = Path(mkdtemp(prefix="behavior-", dir=output))
    code, stdout, stderr, _elapsed = run_mission(args.mission.resolve(), scenario, run_dir, 30)
    stdout_log = run_dir / "stdout.log"
    stderr_log = run_dir / "stderr.log"
    stdout_log.write_text(stdout, encoding="utf-8")
    stderr_log.write_text(stderr, encoding="utf-8")
    records = parse_records(stdout, "M0A_BEHAVIOR|")
    checks = {"process_ok": code == 0 and not stderr.strip(), **check_records(records)}
    passed = all(checks.values())
    report = {"passed": passed, "exit_code": code, "checks": checks, "records": records}
    summary = args.out.resolve() if args.out is not None else run_dir / "summary.json"
    if args.out is not None:
        summary.parent.mkdir(parents=True, exist_ok=True)
        report.update(stdout=str(stdout_log), stderr=str(stderr_log))
    summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(checks)
    print(f"summary={summary}")
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
