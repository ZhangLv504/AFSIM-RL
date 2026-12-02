"""Run isolated AFSIM auxiliary-data diagnostics on passive platforms."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
from pathlib import Path
from tempfile import mkdtemp

from tools.v3_m0a_spike1 import parse_records


PLATFORM = "M0A_AUX_PROBE"
ECHO_PLATFORM = "M0A_AUX_ECHO_PROBE"
ROUNDTRIP_PLATFORM = "M0A_AUX_ROUNDTRIP_PROBE"
MOTION_PLATFORM = "M0A_MOTION_CONTRACT_PROBE"
PLUGIN = "wsf_m0a_auxdata_probe.dll"
DEFAULT_CASES = ("normal", "wrong_type", "motion_contract")
CASES = {
    "normal": {
        "writes": [(1, "integer", 1), (2, "integer", 2)],
        "reads": [(0.5, "missing", None), (1.5, "ok", 1), (2.5, "ok", 2)],
    },
    "wrong_type": {
        "writes": [(1, "string", None)],
        "reads": [(0.5, "missing", None), (1.5, "wrong_type", None), (2.5, "wrong_type", None)],
    },
    "echo": {
        "writes": [(1, "integer", 1), (2, "integer", 2)],
        "reads": [(0.5, "missing", None), (1.5, "ok", 1), (2.5, "ok", 2)],
    },
    "roundtrip": {
        "writes": [
            (1, "integer", 1),
            (1.25, "integer", 11),
            (2, "integer", 2),
            (2.25, "integer", 12),
        ],
        "reads": [
            (0.25, "missing", None),
            (0.5, "missing", None),
            (1.25, "ok", 1),
            (1.5, "ok", 11),
            (2.25, "ok", 2),
            (2.5, "ok", 12),
        ],
    },
}

MOTION_EXPECTED = {
    "requests": [
        {"source": "cpp", "platform": MOTION_PLATFORM, "t": 1, "seq": 1, "skill": 1, "owner": 1},
        {"source": "cpp", "platform": MOTION_PLATFORM, "t": 2, "seq": 2, "skill": 2, "owner": 1},
        {"source": "cpp", "platform": MOTION_PLATFORM, "t": 3, "seq": 1, "skill": 1, "owner": 1},
        {"source": "cpp", "platform": MOTION_PLATFORM, "t": 4, "seq": 3, "skill": 99, "owner": 1},
    ],
    "acks": [
        {
            "source": source,
            "platform": MOTION_PLATFORM,
            "t": time,
            "status": "ok",
            "seq": sequence,
            "result": result,
            "reason": reason,
            "state": 1,
            "owner": 1,
            "active_seq": active_sequence,
        }
        for source, time, sequence, result, reason, active_sequence in (
            ("script", 1.25, 1, 1, 0, 1),
            ("cpp", 1.5, 1, 1, 0, 1),
            ("script", 2.25, 2, 2, 0, 2),
            ("cpp", 2.5, 2, 2, 0, 2),
            ("script", 3.25, 1, 3, 1, 2),
            ("cpp", 3.5, 1, 3, 1, 2),
            ("script", 4.25, 3, 3, 2, 2),
            ("cpp", 4.5, 3, 3, 2, 2),
        )
    ],
    "lifecycle": [
        {
            "source": "script",
            "platform": MOTION_PLATFORM,
            "t": 2.25,
            "seq": 1,
            "state": 4,
            "reason": 4,
            "replaced_by_seq": 2,
        }
    ],
    "samples": [
        {
            "source": "script",
            "platform": MOTION_PLATFORM,
            "phase": phase,
            "t": time,
            "route_size": route_size,
            "extrapolating": False,
        }
        for phase, time, route_size in (
            ("initial", 0.5, 3),
            ("diverted", 1.5, 1),
            ("restored", 2.5, 3),
            ("stale_rejected", 3.5, 3),
            ("unknown_rejected", 4.5, 3),
        )
    ],
}


def expected_records(case: str, stream: str) -> list[dict]:
    if case == "roundtrip":
        sources = {
            "writes": ("cpp", "script", "cpp", "script"),
            "reads": ("script", "cpp", "script", "cpp", "script", "cpp"),
        }[stream]
        platform = ROUNDTRIP_PLATFORM
    elif case == "echo":
        sources = ("cpp", "cpp") if stream == "writes" else ("script", "script", "script")
        platform = ECHO_PLATFORM
    else:
        sources = ("cpp", "cpp", "cpp") if stream == "reads" else ()
        platform = PLATFORM

    expected = []
    for index, (time, status, sequence) in enumerate(CASES[case][stream]):
        record = {"t": time, "platform": platform, "status": status}
        if sources:
            record["source"] = sources[index]
        if sequence is not None:
            record["seq"] = sequence
        expected.append(record)
    return expected


def run_case(mission: Path, scenario: Path, run_dir: Path, plugin_dir: Path, case: str) -> dict:
    run_dir.mkdir()
    try:
        completed = subprocess.run(
            [str(mission), "-es", str(scenario)],
            env={**os.environ, "WSF_PLUGIN_PATH": str(plugin_dir)},
            cwd=run_dir,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=30,
            check=False,
        )
        exit_code, stdout, stderr = completed.returncode, completed.stdout, completed.stderr
    except (OSError, subprocess.TimeoutExpired) as error:
        exit_code, stdout, stderr = None, "", str(error)

    (run_dir / "stdout.log").write_text(stdout, encoding="utf-8")
    (run_dir / "stderr.log").write_text(stderr, encoding="utf-8")
    checks = {"process_ok": exit_code == 0 and not stderr.strip()}
    if case == "motion_contract":
        records = {
            "requests": parse_records(stdout, "M0A_MOTION_REQUEST|"),
            "acks": parse_records(stdout, "M0A_MOTION_ACK|"),
            "lifecycle": parse_records(stdout, "M0A_MOTION_LIFECYCLE|"),
            "samples": parse_records(stdout, "M0A_MOTION_SAMPLE|"),
        }
        for stream, expected in MOTION_EXPECTED.items():
            checks[f"{stream}_match"] = records[stream] == expected
        expected = MOTION_EXPECTED
    else:
        records = {
            "writes": parse_records(stdout, "M0A_AUX_WRITE|"),
            "reads": parse_records(stdout, "M0A_AUX_READ|"),
        }
        for stream in records:
            checks[f"{stream}_match"] = records[stream] == expected_records(case, stream)
        expected = CASES[case]

    return {
        "passed": all(checks.values()),
        "exit_code": exit_code,
        "checks": checks,
        **records,
        "expected": expected,
        "stdout": str(run_dir / "stdout.log"),
        "stderr": str(run_dir / "stderr.log"),
    }


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    workspace = root / "workspace" / "v3_m0a"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mission",
        type=Path,
        default=root / "afsim2.9en" / "swdev" / "src" / "build" / "Release" / "mission.exe",
    )
    parser.add_argument(
        "--plugin",
        type=Path,
        default=workspace / "auxdata-probe-build" / "Release" / PLUGIN,
    )
    parser.add_argument("--out-dir", type=Path, default=workspace / "auxdata-probe-runs")
    parser.add_argument("--out", type=Path, help="write the summary to this JSON path")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--echo", action="store_true", help="run only the fixed C++-to-script diagnostic echo")
    mode.add_argument(
        "--roundtrip",
        action="store_true",
        help="run only the same-platform C++/script request-response exchange",
    )
    mode.add_argument(
        "--motion-contract",
        action="store_true",
        help="run only the managed-unit motion arbitration contract",
    )
    args = parser.parse_args()
    mission, plugin = args.mission.resolve(), args.plugin.resolve()
    summary_path = args.out.resolve() if args.out is not None else None
    if summary_path is not None:
        summary_path.parent.mkdir(parents=True, exist_ok=True)

    setup_error = None
    if not mission.is_file():
        setup_error = f"mission executable not found: {mission}"
    elif not plugin.is_file() or plugin.name != PLUGIN:
        setup_error = f"expected a built {PLUGIN}: {plugin}"
    if setup_error is not None:
        if summary_path is not None:
            summary_path.write_text(
                json.dumps({"passed": False, "setup_error": setup_error}, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
        parser.error(setup_error)

    output = args.out_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    run_dir = Path(mkdtemp(prefix="auxdata-", dir=output))
    plugin_dir = run_dir / "plugins"
    plugin_dir.mkdir()
    shutil.copy2(plugin, plugin_dir / PLUGIN)
    scenarios = root / "scenarios" / "joint_air_ground"
    results = {}
    if args.echo:
        selected_cases = ("echo",)
    elif args.roundtrip:
        selected_cases = ("roundtrip",)
    elif args.motion_contract:
        selected_cases = ("motion_contract",)
    else:
        selected_cases = DEFAULT_CASES
    for case in selected_cases:
        scenario_name = "m0a_motion_contract.txt" if case == "motion_contract" else f"m0a_auxdata_{case}.txt"
        scenario = scenarios / scenario_name
        result = run_case(mission, scenario, run_dir / case, plugin_dir, case)
        results[case] = result
        print(f"{case}: {'PASS' if result['passed'] else 'FAIL'} {result['checks']}")
    passed = all(result["passed"] for result in results.values())
    report = {"passed": passed, "mission": str(mission), "plugin": str(plugin), "cases": results}
    summary = summary_path or run_dir / "summary.json"
    summary.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"summary={summary}")
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
