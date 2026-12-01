"""一次运行 V3-M0a 的四项无武装地面载具检查。"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from tempfile import mkdtemp
from typing import Any


def locate_repeat_failure(group: dict[str, Any], location: str) -> str | None:
    for key in ("failed_runs", "different_runs"):
        if group[key]:
            first = group[key][0]
            return f"{location}.{key}[0] (run={first['run']})"
    if group["records_identical"] is not True:
        return f"{location}.records_identical"
    return None


def locate_failure(check: str, report: dict[str, Any]) -> str | None:
    if check == "motion":
        if report["returncode"] != 0:
            return "$.returncode"
        if report["stderr"].strip():
            return "$.stderr"
        for name, passed in report["checks"].items():
            if passed is False:
                return f"$.checks.{name}"
        if not report["records"]:
            return "$.records"
    elif check == "repeat":
        issue = locate_repeat_failure(report["benchmark"], "$.benchmark")
        if issue:
            return issue
        if not report["records"]:
            return "$.records"
    elif check == "scale":
        if set(report["groups"]) != {"6", "24", "96"}:
            return "$.groups"
        for count, group in report["groups"].items():
            location = f"$.groups.{count}"
            issue = locate_repeat_failure(group, location)
            if issue:
                return issue
            if not group["reference_records"]:
                return f"{location}.reference_records"
    elif check == "parallel":
        if set(report["groups"]) != {"1", "2", "4"}:
            return "$.groups"
        for workers, group in report["groups"].items():
            location = f"$.groups.{workers}"
            for index, batch in enumerate(group["batches"]):
                for key in ("failures", "differences"):
                    if batch[key]:
                        episode = batch[key][0]["episode"]
                        return f"{location}.batches[{index}].{key}[0] (episode={episode})"
                if batch["records_match_serial"] is not True:
                    return f"{location}.batches[{index}].records_match_serial"
            if not group["batches"] or group["records_match_serial"] is not True:
                return f"{location}.records_match_serial"
        if not report["serial_reference_records"]:
            return "$.serial_reference_records"
    return None


def run_check(
    check: str, module: str, options: list[str], root: Path, directory: Path
) -> tuple[dict[str, Any], dict[str, Any]]:
    report_path = directory / f"{check}.json"
    log_path = directory / f"{check}.log"
    command = [sys.executable, "-m", module, "--out", str(report_path), *options]
    print(f"running {check}", flush=True)
    started = time.perf_counter()
    with log_path.open("w", encoding="utf-8") as log:
        try:
            exit_code = subprocess.run(
                command,
                cwd=root,
                stdout=log,
                stderr=subprocess.STDOUT,
                env={**os.environ, "PYTHONIOENCODING": "utf-8"},
                check=False,
            ).returncode
        except OSError as error:
            exit_code = None
            log.write(f"{error}\n")
    elapsed = time.perf_counter() - started
    payload = {}
    issue = None
    try:
        payload = json.loads(report_path.read_text(encoding="utf-8"))
        issue = locate_failure(check, payload)
    except FileNotFoundError:
        issue = "report missing"
    except (OSError, ValueError, AttributeError, KeyError, TypeError, IndexError) as error:
        issue = f"invalid report: {error}"
    if exit_code is None:
        issue = "probe launch failed"
    elif exit_code and issue is None:
        issue = f"probe exit code {exit_code}"

    passed = issue is None
    print(f"{check}: {'PASS' if passed else issue}", flush=True)
    return {
        "passed": passed,
        "exit_code": exit_code,
        "wall_seconds": round(elapsed, 6),
        "failure_location": issue,
        "report": report_path.name if report_path.is_file() else None,
        "log": log_path.name,
    }, payload


def compare_reports(
    results: dict[str, dict[str, Any]], reports: dict[str, dict[str, Any]]
) -> dict[str, str]:
    comparisons = {
        "motion_matches_repeat": "SKIPPED",
        "scale_matches_parallel": "SKIPPED",
    }
    if results["motion"]["passed"] and results["repeat"]["passed"]:
        identical = reports["motion"]["records"] == reports["repeat"]["records"]
        comparisons["motion_matches_repeat"] = "PASS" if identical else "FAIL"
    if results["scale"]["passed"] and results["parallel"]["passed"]:
        snapshots = reports["scale"]["groups"]["96"]["reference_records"]
        identical = snapshots == reports["parallel"]["serial_reference_records"]
        comparisons["scale_matches_parallel"] = "PASS" if identical else "FAIL"
    return comparisons


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("quick", "full"), default="quick")
    parser.add_argument("--mission", type=Path, default=root / "afsim2.9en" / "bin" / "mission.exe")
    parser.add_argument("--out-dir", type=Path, default=root / "workspace" / "v3_m0a" / "regression")
    args = parser.parse_args()

    destination = args.out_dir.resolve()
    destination.mkdir(parents=True, exist_ok=True)
    directory = Path(mkdtemp(prefix=f"{args.profile}-", dir=destination))
    full = args.profile == "full"
    repeat = "20" if full else "2"
    common = ["--mission", str(args.mission.resolve())]
    checks = (
        ("motion", "tools.v3_m0a_spike1", []),
        ("repeat", "tools.v3_m0a_spike1", ["--repeat", repeat]),
        ("scale", "tools.v3_m0a_mobility_scale", ["--counts", "6", "24", "96", "--repeat", repeat]),
        (
            "parallel", "tools.v3_m0a_mobility_parallel",
            ["--workers", "1", "2", "4", "--vehicles", "96",
             "--episodes", "24" if full else "4", "--rounds", "3" if full else "1"],
        ),
    )
    results = {}
    reports = {}
    for check, module, options in checks:
        results[check], reports[check] = run_check(check, module, [*common, *options], root, directory)

    comparisons = compare_reports(results, reports)
    passed = all(result["passed"] for result in results.values()) and all(
        status == "PASS" for status in comparisons.values()
    )
    result = {"profile": args.profile, "passed": passed, "checks": results, "cross_checks": comparisons}
    summary_path = directory / "summary.json"
    summary_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    for name, status in comparisons.items():
        print(f"{name}: {status}")
    print(f"summary={summary_path}")
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
