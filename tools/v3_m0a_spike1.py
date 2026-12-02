"""运行并解析 V3-M0a Spike 1 运动仲裁真引擎探针。"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import subprocess
import time
from collections.abc import Callable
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


def parse_marker_line(line: str, marker: str = MARKER) -> dict[str, Any] | None:
    """把 AFSIM 的 ``M0A_S1|k=v`` 行解析为字典。"""

    start = line.find(marker)
    if start < 0:
        return None
    payload = line[start + len(marker) :].strip()
    result: dict[str, Any] = {}
    for field in payload.split("|"):
        if "=" not in field:
            continue
        key, value = field.split("=", 1)
        result[key] = _parse_scalar(value)
    return result


def parse_records(stdout: str, marker: str = MARKER) -> list[dict[str, Any]]:
    return [
        record for line in stdout.splitlines() if (record := parse_marker_line(line, marker)) is not None
    ]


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


def run_mission(
    mission: Path,
    scenario: Path,
    cwd: Path,
    timeout: float,
    *,
    observe_process: Callable[[subprocess.Popen[str]], None] | None = None,
) -> tuple[int | None, str, str, float]:
    started = time.perf_counter()
    try:
        with subprocess.Popen(
            [str(mission), "-es", str(scenario)],
            cwd=cwd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            errors="replace",
        ) as process:
            try:
                if observe_process is not None:
                    observe_process(process)
                stdout, stderr = process.communicate(timeout=timeout)
            except subprocess.TimeoutExpired:
                process.kill()
                process.communicate()
                raise
            except BaseException:
                process.kill()
                raise
            returncode = process.returncode
    except (OSError, subprocess.TimeoutExpired) as error:
        returncode, stdout, stderr = None, "", str(error)

    return returncode, stdout, stderr, round(time.perf_counter() - started, 6)


def run_probe(mission: Path, scenario: Path, cwd: Path, timeout: float) -> dict[str, Any]:
    returncode, stdout, stderr, wall_seconds = run_mission(mission, scenario, cwd, timeout)
    records = parse_records(stdout)
    if returncode != 0 or stderr.strip():
        print(stdout[-4000:])
        print(stderr[-4000:])
    return {
        "scenario": str(scenario),
        "mission": str(mission),
        "returncode": returncode,
        "wall_seconds": wall_seconds,
        "stderr": stderr,
        "records": records,
        **summarize(records),
    }


def probe_exit_code(result: dict[str, Any]) -> int:
    if result["returncode"] != 0 or result["stderr"].strip():
        return 2
    if not all(value for key, value in result["checks"].items() if key != "missing_samples"):
        return 3
    return 0


def summarize_timings(times: list[float]) -> dict[str, Any] | None:
    if not times:
        return None
    ordered = sorted(times)
    return {
        "min": ordered[0],
        "median": statistics.median(ordered),
        "p95": ordered[math.ceil(0.95 * len(ordered)) - 1],
        "max": ordered[-1],
        "samples": times,
    }


def summarize_repeats(runs: list[dict[str, Any]]) -> dict[str, Any]:
    """比较结构化记录和顺序，并汇总通过检查的运行耗时。"""

    reference = runs[0]["records"]
    first_passed = probe_exit_code(runs[0]) == 0
    failed_runs = []
    different_runs = []
    times = []
    for run_number, result in enumerate(runs, start=1):
        exit_code = probe_exit_code(result)
        if exit_code:
            failed_runs.append({"run": run_number, "exit_code": exit_code, "result": result})
            continue
        times.append(result["wall_seconds"])
        if first_passed and result["records"] != reference:
            different_runs.append({"run": run_number, "records": result["records"]})

    return {
        "attempts": len(runs),
        "passed_runs": len(times),
        "records_identical": not failed_runs and not different_runs,
        "failed_runs": failed_runs,
        "different_runs": different_runs,
        "wall_seconds": summarize_timings(times),
    }


def main() -> int:
    project_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument("--mission", type=Path, default=project_root / "afsim2.9en" / "bin" / "mission.exe")
    parser.add_argument(
        "--scenario",
        type=Path,
        default=project_root / "scenarios" / "joint_air_ground" / "m0a_spike1_motion_arbitration.txt",
    )
    parser.add_argument("--out", type=Path, help="JSON 报告路径")
    parser.add_argument("--timeout", type=float, default=30.0, help="每次运行的进程超时，单位秒")
    parser.add_argument("--repeat", type=int, default=1, help="串行启动次数，使用同一场景与种子")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat 必须大于等于 1")
    if args.timeout <= 0 or not math.isfinite(args.timeout):
        parser.error("--timeout 必须是有限正数")

    mission, scenario = args.mission.resolve(), args.scenario.resolve()
    runs = [run_probe(mission, scenario, project_root, args.timeout) for _ in range(args.repeat)]
    result = runs[0].copy()
    name = "spike1_motion_arbitration.json"
    benchmark = None
    if args.repeat > 1:
        name = "spike1_motion_arbitration_benchmark.json"
        benchmark = summarize_repeats(runs)
        result["benchmark"] = benchmark

    out = args.out or project_root / "workspace" / "v3_m0a" / name
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    if benchmark is None:
        print(json.dumps(result["checks"], ensure_ascii=False, indent=2))
        print(f"records={len(result['records'])} wall_seconds={result['wall_seconds']:.3f} out={out}")
        return probe_exit_code(result)

    print(
        f"runs={benchmark['passed_runs']}/{benchmark['attempts']} "
        f"records_identical={benchmark['records_identical']} out={out}"
    )
    timing = benchmark["wall_seconds"]
    if timing is not None:
        print(f"wall_seconds median={timing['median']:.3f} p95={timing['p95']:.3f} max={timing['max']:.3f}")
    exit_codes = {probe_exit_code(run) for run in runs}
    if 2 in exit_codes:
        return 2
    if not benchmark["records_identical"]:
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
