"""验证隔离无武装场景中的继续行驶、定点停留和恢复。"""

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
EARLY_RELEASE_TIME = 20
EARLY_SAMPLE_TIMES = (PAUSE_TIME, 10.1, 19.9, EARLY_RELEASE_TIME, 20.1, 21, 29.9, 30.1, 31)
EARLY_RELEASE_REFERENCES = ((20.1, 10.1), (21, 11))
DEADLINE_REFERENCES = ((29.9, 19.9), (30.1, 20.1), (31, 21))
TURN_CASES = ("TURN_CONTINUE", "TURN_RESUME")
TURN_PAUSE_TIME = 20
TURN_RESUME_TIME = 30
TURN_SAMPLE_TIMES = (TURN_PAUSE_TIME, 20.1, 21, 24, 29.9, TURN_RESUME_TIME, 30.1, 31, 34, 39.9, 40.1)
TURN_REFERENCE_TIMES = ((30.1, 20.1), (31, 21), (34, 24), (39.9, 29.9), (40.1, 30.1))
POSITION_TOLERANCE_DEG = 1e-7
SPEED_TOLERANCE_MPS = 0.01
CRUISE_SPEED_MPS = 20.0


def same_position(first: dict[str, Any], second: dict[str, Any]) -> bool:
    return all(
        abs(first[axis] - second[axis]) <= POSITION_TOLERANCE_DEG
        for axis in ("north_deg", "east_deg")
    )


def validated_samples(
    records: list[dict[str, Any]], expected_keys: set[tuple[int | float, str]]
) -> dict[tuple[int | float, str], dict[str, Any]] | None:
    samples = [entry for entry in records if entry.get("event") == "sample"]
    by_time_and_case = {(entry.get("t"), entry.get("case")): entry for entry in samples}
    if (
        len(samples) == len(expected_keys)
        and by_time_and_case.keys() == expected_keys
        and all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for entry in samples
            for value in (entry.get("north_deg"), entry.get("east_deg"), entry.get("speed_mps"))
        )
    ):
        return by_time_and_case
    return None


def check_records(records: list[dict[str, Any]]) -> dict[str, bool]:
    choices = [
        (entry.get("t"), entry.get("case"), entry.get("behavior"))
        for entry in records
        if entry.get("event") == "choice"
    ]
    by_time_and_case = validated_samples(records, {(time, case) for time in SAMPLE_TIMES for case in CASES})
    checks = {
        "expected_behavior_choices": choices == [(PAUSE_TIME, "CONTINUE", "continue"), (PAUSE_TIME, "HOLD", "hold")],
        "samples_complete": by_time_and_case is not None,
        "initial_states_match": False,
        "continue_moves_along_route": False,
        "hold_stays_at_start_of_pause": False,
        "resume_restores_cruise_speed": False,
        "resume_matches_reference_route": False,
        "two_waypoint_routes_active": False,
    }
    if by_time_and_case is None:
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
        sample.get("route_size") == 2 and sample.get("extrapolating") == 0
        for sample in by_time_and_case.values()
    )
    return checks


def check_early_release(records: list[dict[str, Any]], case: str = "EARLY_RELEASE") -> dict[str, bool]:
    choices = [
        (entry.get("t"), entry.get("behavior"))
        for entry in records
        if entry.get("event") == "choice" and entry.get("case") == case
    ]
    reference_times = {time for _, time in EARLY_RELEASE_REFERENCES + DEADLINE_REFERENCES}
    reference_times.add(PAUSE_TIME)
    expected_keys = {(time, case) for time in EARLY_SAMPLE_TIMES} | {
        (time, "CONTINUE") for time in reference_times
    }
    comparison_records = [
        entry for entry in records
        if entry.get("case") == case
        or (entry.get("t"), entry.get("case")) in expected_keys
    ]
    samples = validated_samples(comparison_records, expected_keys)
    checks = {
        "early_release_choices_match": choices == [(PAUSE_TIME, "hold"), (EARLY_RELEASE_TIME, "release")],
        "early_release_samples_complete": samples is not None,
        "early_release_initial_state_matches": False,
        "early_release_stays_held_until_release": False,
        "early_release_restores_cruise_speed": False,
        "early_release_starts_from_hold_point": False,
        "early_release_deadline_motion_continuous": False,
        "early_release_two_waypoint_route_active": False,
    }
    if samples is None:
        return checks

    early = {time: samples[time, case] for time in EARLY_SAMPLE_TIMES}
    reference = {time: samples[time, "CONTINUE"] for time in reference_times}
    hold_start = early[PAUSE_TIME]
    checks["early_release_initial_state_matches"] = (
        same_position(hold_start, reference[PAUSE_TIME])
        and abs(hold_start["speed_mps"] - CRUISE_SPEED_MPS) <= SPEED_TOLERANCE_MPS
    )
    checks["early_release_stays_held_until_release"] = all(
        abs(sample["speed_mps"]) <= SPEED_TOLERANCE_MPS and same_position(sample, hold_start)
        for time, sample in early.items()
        if PAUSE_TIME < time <= EARLY_RELEASE_TIME
    )
    checks["early_release_restores_cruise_speed"] = all(
        abs(sample["speed_mps"] - CRUISE_SPEED_MPS) <= SPEED_TOLERANCE_MPS
        for time, sample in early.items()
        if time > EARLY_RELEASE_TIME
    )
    checks["early_release_starts_from_hold_point"] = all(
        same_position(early[time], reference[reference_time])
        for time, reference_time in EARLY_RELEASE_REFERENCES
    )

    # Compare displacement from just before the original deadline.
    before_deadline, reference_start = DEADLINE_REFERENCES[0]
    checks["early_release_deadline_motion_continuous"] = all(
        abs(
            (early[time][axis] - early[before_deadline][axis])
            - (reference[reference_time][axis] - reference[reference_start][axis])
        ) <= POSITION_TOLERANCE_DEG
        for time, reference_time in DEADLINE_REFERENCES[1:]
        for axis in ("north_deg", "east_deg")
    )
    checks["early_release_two_waypoint_route_active"] = all(
        sample.get("route_size") == 2 and sample.get("extrapolating") == 0 for sample in early.values()
    )
    return checks


def check_cruise_resume(records: list[dict[str, Any]]) -> dict[str, bool]:
    case = "CRUISE_RESUME"
    checks = check_early_release(records, case)
    acceptance = [
        (entry.get("t"), entry.get("accepted"))
        for entry in records
        if entry.get("case") == case and entry.get("event") == "choice" and entry.get("behavior") == "release"
    ]
    route_samples = [
        tuple(entry.get(name) for name in ("t", "start_north", "start_east", "end_north", "end_east"))
        for entry in records
        if entry.get("case") == case and entry.get("event") == "route"
    ]
    checks["cruise_resume_command_accepted"] = acceptance == [(EARLY_RELEASE_TIME, 1)]
    checks["cruise_resume_waypoints_match"] = route_samples == [
        (time, 0, 0, 0.01, 0) for time in (EARLY_RELEASE_TIME, 20.1, 30.1)
    ]
    return checks


def check_turn_resume(records: list[dict[str, Any]]) -> dict[str, bool]:
    continue_case, resume_case = TURN_CASES
    choices = [
        (entry.get("case"), entry.get("t"), entry.get("behavior"), entry.get("accepted"))
        for entry in records if entry.get("event") == "choice"
    ]
    samples = validated_samples(records, {(time, case) for time in TURN_SAMPLE_TIMES for case in TURN_CASES})
    checks = {
        "turn_resume_choices_match": choices == [
            (resume_case, TURN_PAUSE_TIME, "hold", None),
            (resume_case, TURN_RESUME_TIME, "resume", 1),
        ],
        "turn_samples_complete": samples is not None,
        "turn_initial_states_match": False,
        "turn_holds_until_resume": False,
        "turn_restores_cruise_speed": False,
        "turn_matches_reference_trajectory": False,
        "turn_waypoint_reached_after_hold": False,
        "turn_routes_active": False,
    }
    if samples is None:
        return checks

    continued = {time: samples[time, continue_case] for time in TURN_SAMPLE_TIMES}
    resumed = {time: samples[time, resume_case] for time in TURN_SAMPLE_TIMES}
    hold_start = resumed[TURN_PAUSE_TIME]
    checks["turn_initial_states_match"] = (
        same_position(hold_start, continued[TURN_PAUSE_TIME])
        and abs(hold_start["speed_mps"] - CRUISE_SPEED_MPS) <= SPEED_TOLERANCE_MPS
        and all(abs(row["speed_mps"] - CRUISE_SPEED_MPS) <= SPEED_TOLERANCE_MPS for row in continued.values())
    )
    checks["turn_holds_until_resume"] = all(
        abs(sample["speed_mps"]) <= SPEED_TOLERANCE_MPS and same_position(sample, hold_start)
        for time, sample in resumed.items()
        if TURN_PAUSE_TIME < time <= TURN_RESUME_TIME
    )
    checks["turn_restores_cruise_speed"] = all(
        abs(sample["speed_mps"] - CRUISE_SPEED_MPS) <= SPEED_TOLERANCE_MPS
        for time, sample in resumed.items()
        if time > TURN_RESUME_TIME
    )
    checks["turn_matches_reference_trajectory"] = (
        all(same_position(resumed[time], continued[reference]) for time, reference in TURN_REFERENCE_TIMES)
        and resumed[34]["east_deg"] > resumed[31]["east_deg"] + POSITION_TOLERANCE_DEG
    )
    waypoints = [entry for entry in records if entry.get("event") == "turn_waypoint"]
    if [entry.get("case") for entry in waypoints] == list(TURN_CASES):
        first, second = (entry.get("t") for entry in waypoints)
        checks["turn_waypoint_reached_after_hold"] = (
            isinstance(first, (int, float))
            and isinstance(second, (int, float))
            and 21 < first < 24
            and 31 < second < 34
            and math.isclose(second - first, TURN_RESUME_TIME - TURN_PAUSE_TIME, rel_tol=0, abs_tol=0.001)
        )
    checks["turn_routes_active"] = all(
        sample.get("route_size") == 3 and sample.get("extrapolating") == 0 for sample in samples.values()
    )
    return checks


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, default=root / "afsim2.9en" / "bin" / "mission.exe")
    parser.add_argument("--out-dir", type=Path, default=root / "workspace" / "v3_m0a" / "neutral-behavior")
    parser.add_argument("--out", type=Path, help="指定摘要 JSON 的输出位置")
    resume_mode = parser.add_mutually_exclusive_group()
    resume_mode.add_argument("--early-release", action="store_true", help="检查显式解除后的速度及位置连续性")
    resume_mode.add_argument("--cruise-resume", action="store_true", help="检查保留路线的巡航速度恢复")
    resume_mode.add_argument("--turn-resume", action="store_true", help="检查转弯航点附近的巡航速度恢复")
    args = parser.parse_args()

    compare_early_resume = args.early_release or args.cruise_resume
    if args.turn_resume:
        scenario_name = "m0a_neutral_turn_resume.txt"
        prefix = "turn-resume-"
    elif compare_early_resume:
        scenario_name = "m0a_neutral_early_release.txt"
        prefix = "early-release-" if args.early_release else "cruise-resume-"
    else:
        scenario_name = "m0a_neutral_continue_hold.txt"
        prefix = "behavior-"
    scenario = root / "scenarios" / "joint_air_ground" / scenario_name
    output = args.out_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    run_dir = Path(mkdtemp(prefix=prefix, dir=output))
    code, stdout, stderr, _elapsed = run_mission(args.mission.resolve(), scenario, run_dir, 30)
    stdout_log = run_dir / "stdout.log"
    stderr_log = run_dir / "stderr.log"
    stdout_log.write_text(stdout, encoding="utf-8")
    stderr_log.write_text(stderr, encoding="utf-8")
    records = parse_records(stdout, "M0A_BEHAVIOR|")
    process_ok = code == 0 and not stderr.strip()
    checks = {"process_ok": process_ok}
    if process_ok:
        if args.turn_resume:
            checks.update(check_turn_resume(records))
        elif compare_early_resume:
            base_records = [entry for entry in records if entry.get("case") in CASES and entry.get("t") in SAMPLE_TIMES]
            checks.update(check_records(base_records))
            if args.early_release:
                checks.update(check_early_release(records))
            else:
                checks.update(check_cruise_resume(records))
        else:
            checks.update(check_records(records))
    passed = all(checks.values())
    failure_stage = None
    if not passed:
        failure_stage = "checks" if process_ok else "process"
    process_diagnostics = {
        stream: content.strip()[-1000:]
        for stream, content in (("stdout", stdout), ("stderr", stderr))
        if not process_ok and content.strip()
    }
    report = {
        "passed": passed,
        "exit_code": code,
        "failure_stage": failure_stage,
        "process_diagnostics": process_diagnostics,
        "checks": checks,
        "records": records,
        "stdout": str(stdout_log),
        "stderr": str(stderr_log),
    }
    summary = args.out.resolve() if args.out is not None else run_dir / "summary.json"
    if args.out is not None:
        summary.parent.mkdir(parents=True, exist_ok=True)
    summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
    if failure_stage is not None:
        print(f"failure_stage={failure_stage} exit_code={code}")
    for stream, excerpt in process_diagnostics.items():
        print(f"{stream}: {excerpt}")
    print(checks)
    print(f"summary={summary}")
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
