"""Verify the isolated scripted route-conflict comparison."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from tempfile import mkdtemp
from typing import Any

from tools.v3_m0a_spike1 import parse_records, run_mission


CASES = ("UNGUARDED", "GUARDED")
EXPECTED_DECISIONS = [
    (10, "UNGUARDED", "detour_fixture", "accepted"),
    (10, "GUARDED", "detour_fixture", "accepted"),
    (12, "UNGUARDED", "route_script", "accepted"),
    (12, "GUARDED", "route_script", "blocked"),
    (20, "GUARDED", "detour_fixture", "released"),
    (21, "UNGUARDED", "route_script", "accepted"),
    (21, "GUARDED", "route_script", "accepted"),
]
EXPECTED_ROUTES = {
    (11, "UNGUARDED"): 1,
    (11, "GUARDED"): 1,
    (18, "UNGUARDED"): 3,
    (18, "GUARDED"): 1,
    (24, "UNGUARDED"): 3,
    (24, "GUARDED"): 3,
}


def check_records(records: list[dict[str, Any]]) -> dict[str, bool]:
    decisions = [
        (entry.get("t"), entry.get("case"), entry.get("source"), entry.get("status"))
        for entry in records
        if entry.get("event") == "decision"
    ]
    samples = [entry for entry in records if entry.get("event") == "sample"]
    routes = {(entry.get("t"), entry.get("case")): entry.get("route_size") for entry in samples}
    sample_keys_match = len(samples) == len(EXPECTED_ROUTES) and routes.keys() == EXPECTED_ROUTES.keys()
    moving_on_route = all(entry.get("extrapolating") == 0 for entry in samples)
    east_displacement = {(entry.get("t"), entry.get("case")): entry.get("east_deg") for entry in samples}
    motion_observed = sample_keys_match and all(
        isinstance(value, (int, float)) for value in east_displacement.values()
    )
    if motion_observed:
        motion_observed = (
            all(east_displacement[11, case] > 0 for case in CASES)
            and east_displacement[18, "GUARDED"] > east_displacement[11, "GUARDED"]
            and east_displacement[18, "UNGUARDED"] < east_displacement[11, "UNGUARDED"]
            and east_displacement[18, "GUARDED"] > east_displacement[18, "UNGUARDED"]
        )
    return {
        "source_decisions_match": decisions == EXPECTED_DECISIONS,
        "active_routes_match": sample_keys_match and routes == EXPECTED_ROUTES and moving_on_route,
        "detour_visible_in_position": motion_observed,
    }


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, default=root / "afsim2.9en" / "bin" / "mission.exe")
    parser.add_argument("--out-dir", type=Path, default=root / "workspace" / "v3_m0a" / "route-conflict")
    args = parser.parse_args()
    scenario = root / "scenarios" / "joint_air_ground" / "m0a_neutral_route_conflict.txt"
    output = args.out_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    run_dir = Path(mkdtemp(prefix="conflict-", dir=output))
    code, stdout, stderr, _elapsed = run_mission(args.mission.resolve(), scenario, run_dir, 30)
    (run_dir / "stdout.log").write_text(stdout, encoding="utf-8")
    (run_dir / "stderr.log").write_text(stderr, encoding="utf-8")
    records = parse_records(stdout, "M0A_CONFLICT|")
    checks = {"process_ok": code == 0 and not stderr.strip(), **check_records(records)}
    passed = all(checks.values())
    report = {"passed": passed, "exit_code": code, "checks": checks, "records": records}
    summary = run_dir / "summary.json"
    summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(checks)
    print(f"summary={summary}")
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
