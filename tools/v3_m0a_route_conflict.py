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
    (10, "REJECTED", "detour_fixture", "native_rejected"),
    (12, "UNGUARDED", "route_script", "accepted"),
    (12, "GUARDED", "route_script", "blocked"),
    (12, "REJECTED", "route_script", "accepted"),
    (20, "GUARDED", "detour_fixture", "released"),
    (21, "UNGUARDED", "route_script", "accepted"),
    (21, "GUARDED", "route_script", "accepted"),
]
EXPECTED_ROUTES = {
    (9, "REJECTED"): 3,
    (11, "UNGUARDED"): 1,
    (11, "GUARDED"): 1,
    (11, "REJECTED"): 3,
    (18, "UNGUARDED"): 3,
    (18, "GUARDED"): 1,
    (18, "REJECTED"): 3,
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
    by_time_and_case = {(entry.get("t"), entry.get("case")): entry for entry in samples}
    routes = {key: entry.get("route_size") for key, entry in by_time_and_case.items()}
    sample_keys_match = len(samples) == len(EXPECTED_ROUTES) and routes.keys() == EXPECTED_ROUTES.keys()
    moving_on_route = all(entry.get("extrapolating") == 0 for entry in samples)
    east_displacement = {key: entry.get("east_deg") for key, entry in by_time_and_case.items()}
    positions_available = sample_keys_match and all(
        isinstance(value, (int, float)) for value in east_displacement.values()
    )
    motion_observed = (
        positions_available
        and all(east_displacement[11, case] > 0 for case in CASES)
        and east_displacement[18, "GUARDED"] > east_displacement[11, "GUARDED"]
        and east_displacement[18, "UNGUARDED"] < east_displacement[11, "UNGUARDED"]
        and east_displacement[18, "GUARDED"] > east_displacement[18, "UNGUARDED"]
    )

    route_preserved_after_rejection = False
    protection_stayed_off = False
    if positions_available:
        rejected_samples = [by_time_and_case[t, "REJECTED"] for t in (9, 11, 18)]
        north_before, north_after = (entry.get("north_deg") for entry in rejected_samples[:2])
        # A northbound fixture should have no measurable eastward displacement.
        route_preserved_after_rejection = (
            isinstance(north_before, (int, float))
            and isinstance(north_after, (int, float))
            and north_after > north_before
            and all(abs(entry["east_deg"]) <= 1e-6 for entry in rejected_samples)
        )
        protection_stayed_off = all(entry.get("detour_active") == 0 for entry in rejected_samples)

    return {
        "source_decisions_match": decisions == EXPECTED_DECISIONS,
        "active_routes_match": sample_keys_match and routes == EXPECTED_ROUTES and moving_on_route,
        "detour_visible_in_position": motion_observed,
        "rejected_vehicle_stayed_on_course": route_preserved_after_rejection,
        "rejected_detour_left_protection_off": protection_stayed_off,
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
