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
PLUGIN = "wsf_m0a_auxdata_probe.dll"
READ_ONLY_CASES = ("normal", "wrong_type")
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
}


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
    records = {
        "writes": parse_records(stdout, "M0A_AUX_WRITE|"),
        "reads": parse_records(stdout, "M0A_AUX_READ|"),
    }
    checks = {"process_ok": exit_code == 0 and not stderr.strip()}
    platform = ECHO_PLATFORM if case == "echo" else PLATFORM
    for stream in records:
        expected_records = []
        for time, status, sequence in CASES[case][stream]:
            record = {"t": time, "platform": platform, "status": status}
            if case == "echo":
                record["source"] = "cpp" if stream == "writes" else "script"
            if sequence is not None:
                record["seq"] = sequence
            expected_records.append(record)
        checks[f"{stream}_match"] = records[stream] == expected_records

    return {
        "passed": all(checks.values()),
        "exit_code": exit_code,
        "checks": checks,
        **records,
        "expected": CASES[case],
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
    parser.add_argument("--echo", action="store_true", help="run only the fixed C++-to-script diagnostic echo")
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
    for case in ("echo",) if args.echo else READ_ONLY_CASES:
        scenario = scenarios / f"m0a_auxdata_{case}.txt"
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
