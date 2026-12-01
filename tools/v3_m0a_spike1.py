"""运行并解析 V3-M0a Spike 1 运动仲裁真引擎探针。"""

from __future__ import annotations

import argparse
import json
import subprocess
import time
from pathlib import Path
from typing import Any


MARKER = "M0A_S1|"
CASES = (
    "CONTROL",
    "GOTO_LOCATION",
    "SPEED_DROP_ROUTE",
    "SPEED_KEEP_ROUTE",
    "TURN_HEADING",
    "SCRIPT_REASSERTS_ROUTE",
)
PHASES = (
    "before_command",
    "after_command",
    "diverted",
    "after_recover",
    "recovered",
)
COMMAND_CASES = set(CASES) - {"CONTROL"}
RECOVERY_CASES = {"GOTO_LOCATION", "SPEED_DROP_ROUTE", "TURN_HEADING"}


def _parse_scalar(value: str) -> Any:
    lowered = value.lower()
    if lowered == "true":
        return True
    if lowered == "false":
        return False
    try:
        return int(value)
    except ValueError:
        try:
            return float(value)
        except ValueError:
            return value


def parse_marker_line(line: str) -> dict[str, Any] | None:
    """把 AFSIM 的 ``M0A_S1|k=v`` 行解析为字典。"""

    start = line.find(MARKER)
    if start < 0:
        return None
    payload = line[start + len(MARKER) :].strip()
    result: dict[str, Any] = {}
    for field in payload.split("|"):
        if "=" not in field:
            continue
        key, value = field.split("=", 1)
        result[key] = _parse_scalar(value)
    return result


def parse_records(stdout: str) -> list[dict[str, Any]]:
    return [record for line in stdout.splitlines() if (record := parse_marker_line(line)) is not None]


def check_motion_behavior(samples: dict[str, dict[str, dict[str, Any]]]) -> dict[str, bool]:
    """根据各阶段样本判定本 spike 要确认的 route/外推语义。"""

    before = {case: phases.get("before_command", {}) for case, phases in samples.items()}
    after = {case: phases.get("after_command", {}) for case, phases in samples.items()}
    diverted = {case: phases.get("diverted", {}) for case, phases in samples.items()}
    recovered = {case: phases.get("after_recover", {}) for case, phases in samples.items()}

    return {
        "control_keeps_default_route": (
            before["CONTROL"].get("route_size") == 3
            and after["CONTROL"].get("route_size") == 3
            and after["CONTROL"].get("extrapolating") == 0
        ),
        "goto_location_replaces_active_route": (
            before["GOTO_LOCATION"].get("route_size") == 3
            and after["GOTO_LOCATION"].get("route_size") == 1
        ),
        "goto_return_restores_default_route": (
            recovered["GOTO_LOCATION"].get("route_size") == 3
            and recovered["GOTO_LOCATION"].get("extrapolating") == 0
        ),
        "speed_default_enters_extrapolation": (
            after["SPEED_DROP_ROUTE"].get("route_size") == 3
            and after["SPEED_DROP_ROUTE"].get("extrapolating") == 1
            and diverted["SPEED_DROP_ROUTE"].get("extrapolating") == 1
        ),
        "speed_keep_preserves_route": (
            after["SPEED_KEEP_ROUTE"].get("route_size") == 3
            and after["SPEED_KEEP_ROUTE"].get("extrapolating") == 0
            and diverted["SPEED_KEEP_ROUTE"].get("extrapolating") == 0
        ),
        "turn_heading_enters_extrapolation": (
            after["TURN_HEADING"].get("route_size") == 3
            and after["TURN_HEADING"].get("extrapolating") == 1
            and diverted["TURN_HEADING"].get("extrapolating") == 1
        ),
        "return_to_route_recovers_extrapolators": (
            recovered["SPEED_DROP_ROUTE"].get("extrapolating") == 0
            and recovered["TURN_HEADING"].get("extrapolating") == 0
            and recovered["SPEED_DROP_ROUTE"].get("route_size") == 3
            and recovered["TURN_HEADING"].get("route_size") == 3
        ),
        "accepted_command_can_be_silently_overwritten": (
            after["SCRIPT_REASSERTS_ROUTE"].get("route_size") == 1
            and diverted["SCRIPT_REASSERTS_ROUTE"].get("route_size") == 3
            and diverted["SCRIPT_REASSERTS_ROUTE"].get("extrapolating") == 0
        ),
    }


def summarize(records: list[dict[str, Any]]) -> dict[str, Any]:
    commands = {
        str(record["case"]): record
        for record in records
        if record.get("event") == "command"
    }
    recoveries = {
        str(record["case"]): record
        for record in records
        if record.get("event") == "recover"
    }
    samples: dict[str, dict[str, dict[str, Any]]] = {case: {} for case in CASES}
    for record in records:
        if record.get("event") != "sample":
            continue
        case = str(record.get("case"))
        phase = str(record.get("phase"))
        if case in samples:
            samples[case][phase] = record

    missing = [
        f"{case}:{phase}"
        for case in CASES
        for phase in PHASES
        if phase not in samples[case]
    ]
    accepted_commands = commands.keys() == COMMAND_CASES and all(
        item.get("accepted") == 1 for item in commands.values()
    )
    accepted_recoveries = recoveries.keys() == RECOVERY_CASES and all(
        item.get("accepted") == 1 for item in recoveries.values()
    )

    behavior_checks = check_motion_behavior(samples) if not missing else {}
    return {
        "cases": samples,
        "commands": commands,
        "recoveries": recoveries,
        "checks": {
            "all_samples_present": not missing,
            "missing_samples": missing,
            "all_commands_accepted": accepted_commands,
            "all_recoveries_accepted": accepted_recoveries,
            **behavior_checks,
        },
    }


def main() -> int:
    project_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mission",
        type=Path,
        default=project_root / "afsim2.9en" / "bin" / "mission.exe",
    )
    parser.add_argument(
        "--scenario",
        type=Path,
        default=project_root / "scenarios" / "joint_air_ground" / "m0a_spike1_motion_arbitration.txt",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=project_root / "workspace" / "v3_m0a" / "spike1_motion_arbitration.json",
    )
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args()

    started = time.perf_counter()
    completed = subprocess.run(
        [str(args.mission.resolve()), "-es", str(args.scenario.resolve())],
        cwd=project_root,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=args.timeout,
        check=False,
    )
    wall_seconds = time.perf_counter() - started
    records = parse_records(completed.stdout)
    summary = summarize(records)
    result = {
        "scenario": str(args.scenario.resolve()),
        "mission": str(args.mission.resolve()),
        "returncode": completed.returncode,
        "wall_seconds": round(wall_seconds, 6),
        "stderr": completed.stderr,
        "records": records,
        **summary,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    print(json.dumps(result["checks"], ensure_ascii=False, indent=2))
    print(f"records={len(records)} wall_seconds={wall_seconds:.3f} out={args.out}")

    checks = result["checks"]
    if completed.returncode != 0 or completed.stderr.strip():
        print(completed.stdout[-4000:])
        print(completed.stderr[-4000:])
        return 2
    if not all(value for key, value in checks.items() if key != "missing_samples"):
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
