"""Run the V3-M0a Spike 2 four-skill micro-scenario in AFSIM."""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import time
from pathlib import Path
from tempfile import mkdtemp
from typing import Any

from tools.v3_m0a_spike1 import parse_records


MARKER = "M0A_S2|"
SKILLS = {"ADVANCE_COVER", "EVADE_NOTCH", "SEARCH_ACTIVE", "EMCON_SILENT"}


def _sample(records: list[dict[str, Any]], unit: str, phase: str) -> dict[str, Any]:
    return next(
        (
            record
            for record in records
            if record.get("event") == "sample"
            and record.get("unit") == unit
            and record.get("phase") == phase
        ),
        {},
    )


def analyze(records: list[dict[str, Any]], terrain_profile: str) -> dict[str, Any]:
    terrain = next((record for record in records if record.get("event") == "terrain"), {})
    skill_entries = [record for record in records if record.get("event") == "skill_enter"]
    tank_initial = _sample(records, "TANK1", "initial")
    tank_advanced = _sample(records, "TANK1", "advanced")
    air_initial = _sample(records, "AIR1", "initial")
    air_notching = _sample(records, "AIR1", "notching")
    sam_silent = _sample(records, "SAM1", "silent")
    sam_active = _sample(records, "SAM1", "active")
    sam_silent_again = _sample(records, "SAM1", "silent_again")

    displacement = math.hypot(
        float(tank_advanced.get("lat", 0)) - float(tank_initial.get("lat", 0)),
        float(tank_advanced.get("lon", 0)) - float(tank_initial.get("lon", 0)),
    )
    terrain_values = [float(terrain.get(key, 0)) for key in ("elev_a", "elev_b")]
    checks = {
        "terrain_profile_matches": terrain.get("profile") == terrain_profile,
        "terrain_values_match_profile": (
            all(value > 0 for value in terrain_values)
            if terrain_profile == "dted"
            else terrain_values == [0.0, 0.0]
        ),
        "all_skills_entered": {entry.get("skill") for entry in skill_entries} == SKILLS,
        "all_skill_commands_accepted": bool(skill_entries)
        and all(entry.get("accepted") == 1 for entry in skill_entries),
        "advance_cover_moves_on_named_route": (
            displacement > 0.00005
            and tank_advanced.get("route_size") == 3
            and float(tank_advanced.get("speed", 0)) > 0
        ),
        "evade_notch_changes_heading": (
            abs(float(air_initial.get("heading", 0))) < 5
            and 60 <= float(air_notching.get("heading", 0)) <= 120
        ),
        "emcon_silent_disables_search": sam_silent.get("sensor_on") == 0
        and sam_silent_again.get("sensor_on") == 0,
        "search_active_enables_search_and_tracks": sam_active.get("sensor_on") == 1
        and int(sam_active.get("active_track_count", 0)) >= 1,
    }
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "terrain": terrain,
        "skill_entries": skill_entries,
        "samples": {
            "tank_initial": tank_initial,
            "tank_advanced": tank_advanced,
            "air_initial": air_initial,
            "air_notching": air_notching,
            "sam_silent": sam_silent,
            "sam_active": sam_active,
            "sam_silent_again": sam_silent_again,
        },
        "tank_displacement_degrees": displacement,
    }


def render_scenario(template: str, dted_dir: Path | None) -> tuple[str, str]:
    if dted_dir is None:
        terrain_profile = "flat"
        terrain_block = "# terrain disabled for the flat control"
    else:
        terrain_profile = "dted"
        terrain_path = dted_dir.resolve().as_posix()
        terrain_block = (
            "terrain\n"
            f"   raw_dted 2 {terrain_path} 39 -107 40 -106\n"
            "end_terrain"
        )
    return (
        template.replace("@TERRAIN_BLOCK@", terrain_block).replace(
            "@TERRAIN_PROFILE@", terrain_profile
        ),
        terrain_profile,
    )


def run_once(mission: Path, scenario_text: str, profile: str, run_dir: Path) -> dict[str, Any]:
    run_dir.mkdir()
    scenario = run_dir / "scenario.txt"
    scenario.write_text(scenario_text, encoding="utf-8")
    started = time.perf_counter()
    try:
        completed = subprocess.run(
            [str(mission), "-es", str(scenario)],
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
    wall_seconds = time.perf_counter() - started
    (run_dir / "stdout.log").write_text(stdout, encoding="utf-8")
    (run_dir / "stderr.log").write_text(stderr, encoding="utf-8")
    records = parse_records(stdout, MARKER)
    analysis = analyze(records, profile)
    process_ok = exit_code == 0 and not stderr.strip()
    return {
        "passed": process_ok and analysis["passed"],
        "exit_code": exit_code,
        "wall_seconds": wall_seconds,
        "checks": {"process_ok": process_ok, **analysis["checks"]},
        "records": records,
        "analysis": analysis,
        "stdout": str(run_dir / "stdout.log"),
        "stderr": str(run_dir / "stderr.log"),
    }


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, default=root / "afsim2.9en" / "bin" / "mission.exe")
    parser.add_argument("--scenario", type=Path, default=root / "scenarios" / "joint_air_ground" / "m0a_skill_semantics.txt")
    parser.add_argument(
        "--dted-dir",
        type=Path,
        default=root / "afsim2.9en" / "demos" / "coverage_demos" / "dted",
        help="DTED root containing w107/n39.dt2",
    )
    parser.add_argument("--flat", action="store_true", help="disable DTED and run the flat control")
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--out-dir", type=Path, default=root / "workspace" / "v3_m0a" / "skill-semantics")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()

    mission = args.mission.resolve()
    scenario_path = args.scenario.resolve()
    dted_dir = None if args.flat else args.dted_dir.resolve()
    setup_error = None
    if not mission.is_file():
        setup_error = f"mission executable not found: {mission}"
    elif not scenario_path.is_file():
        setup_error = f"scenario template not found: {scenario_path}"
    elif dted_dir is not None and not (dted_dir / "w107" / "n39.dt2").is_file():
        setup_error = f"Colorado DTED2 tile not found: {dted_dir / 'w107' / 'n39.dt2'}"
    elif args.repeat < 1:
        setup_error = "repeat must be at least 1"
    if setup_error:
        if args.out:
            args.out.resolve().write_text(
                json.dumps({"passed": False, "setup_error": setup_error}, indent=2),
                encoding="utf-8",
            )
        parser.error(setup_error)

    scenario_text, profile = render_scenario(scenario_path.read_text(encoding="utf-8"), dted_dir)
    output = args.out_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    directory = Path(mkdtemp(prefix=f"{profile}-", dir=output))
    runs = [
        run_once(mission, scenario_text, profile, directory / f"run-{index:02d}")
        for index in range(1, args.repeat + 1)
    ]
    reference = runs[0]["records"]
    records_identical = all(run["records"] == reference for run in runs[1:])
    passed = all(run["passed"] for run in runs) and records_identical
    report = {
        "passed": passed,
        "profile": profile,
        "repeat": args.repeat,
        "records_identical": records_identical,
        "runs": runs,
    }
    summary = args.out.resolve() if args.out else directory / "summary.json"
    summary.parent.mkdir(parents=True, exist_ok=True)
    summary.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"profile={profile} repeat={args.repeat} passed={passed} records_identical={records_identical}")
    print(f"summary={summary}")
    return 0 if passed else 2


if __name__ == "__main__":
    raise SystemExit(main())
