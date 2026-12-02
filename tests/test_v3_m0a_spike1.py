from __future__ import annotations

import json
from pathlib import Path

from tools.v3_m0a_mobility_parallel import summarize_batch
from tools.v3_m0a_mobility_regression import locate_failure
from tools.v3_m0a_mobility_scale import analyze_output
from tools.v3_m0a_auxdata_probe import MOTION_EXPECTED, expected_records
from tools.v3_m0a_skill_semantics import analyze as analyze_skill_semantics
from tools.v3_m0a_spike1 import check_motion_behavior, parse_marker_line, summarize, summarize_repeats


def test_parse_marker_line_accepts_afsim_prefix_and_scalar_types() -> None:
    record = parse_marker_line(
        "mission: M0A_S1|event=sample|case=CONTROL|t=5|speed=20.5|extrapolating=false"
    )

    assert record == {
        "event": "sample",
        "case": "CONTROL",
        "t": 5,
        "speed": 20.5,
        "extrapolating": False,
    }


def test_summarize_reports_missing_samples_and_command_coverage() -> None:
    records = [
        {"event": "command", "case": "GOTO_LOCATION", "accepted": True},
        {"event": "command", "case": "SPEED_DROP_ROUTE", "accepted": True},
        {"event": "command", "case": "SPEED_KEEP_ROUTE", "accepted": True},
        {"event": "command", "case": "TURN_HEADING", "accepted": True},
        {"event": "command", "case": "SCRIPT_REASSERTS_ROUTE", "accepted": True},
        {"event": "recover", "case": "GOTO_LOCATION", "accepted": True},
        {"event": "recover", "case": "SPEED_DROP_ROUTE", "accepted": True},
        {"event": "recover", "case": "TURN_HEADING", "accepted": True},
    ]

    result = summarize(records)

    assert result["checks"]["all_commands_accepted"] is True
    assert result["checks"]["all_recoveries_accepted"] is True
    assert result["checks"]["all_samples_present"] is False
    assert "CONTROL:before_command" in result["checks"]["missing_samples"]

    records[0]["accepted"] = "unknown"
    assert summarize(records)["checks"]["all_commands_accepted"] is False
    records[0].update(case="UNEXPECTED", accepted=True)
    assert summarize(records)["checks"]["all_commands_accepted"] is False


def test_check_motion_behavior_encodes_spike_acceptance_rules() -> None:
    samples = {
        "CONTROL": {
            "before_command": {"route_size": 3, "extrapolating": 0},
            "after_command": {"route_size": 3, "extrapolating": 0},
            "diverted": {"route_size": 3, "extrapolating": 0},
            "after_recover": {"route_size": 3, "extrapolating": 0},
        },
        "GOTO_LOCATION": {
            "before_command": {"route_size": 3, "extrapolating": 0},
            "after_command": {"route_size": 1, "extrapolating": 0},
            "diverted": {"route_size": 1, "extrapolating": 0},
            "after_recover": {"route_size": 3, "extrapolating": 0},
        },
        "SPEED_DROP_ROUTE": {
            "before_command": {"route_size": 3, "extrapolating": 0},
            "after_command": {"route_size": 3, "extrapolating": 1},
            "diverted": {"route_size": 3, "extrapolating": 1},
            "after_recover": {"route_size": 3, "extrapolating": 0},
        },
        "SPEED_KEEP_ROUTE": {
            "before_command": {"route_size": 3, "extrapolating": 0},
            "after_command": {"route_size": 3, "extrapolating": 0},
            "diverted": {"route_size": 3, "extrapolating": 0},
            "after_recover": {"route_size": 3, "extrapolating": 0},
        },
        "TURN_HEADING": {
            "before_command": {"route_size": 3, "extrapolating": 0},
            "after_command": {"route_size": 3, "extrapolating": 1},
            "diverted": {"route_size": 3, "extrapolating": 1},
            "after_recover": {"route_size": 3, "extrapolating": 0},
        },
        "SCRIPT_REASSERTS_ROUTE": {
            "before_command": {"route_size": 3, "extrapolating": 0},
            "after_command": {"route_size": 1, "extrapolating": 0},
            "diverted": {"route_size": 3, "extrapolating": 0},
            "after_recover": {"route_size": 3, "extrapolating": 0},
        },
    }

    checks = check_motion_behavior(samples)

    assert checks
    assert all(checks.values())

    del samples["CONTROL"]["after_command"]["extrapolating"]
    assert check_motion_behavior(samples)["control_keeps_default_route"] is False


def test_summarize_repeats_compares_order_and_excludes_failed_timing() -> None:
    records = [{"event": "first"}, {"event": "second"}]
    first = {
        "records": records,
        "returncode": 0,
        "stderr": "",
        "checks": {"all_samples_present": True},
        "wall_seconds": 0.25,
    }
    second = {**first, "wall_seconds": 0.5}
    repeated = summarize_repeats([first, second])
    assert repeated["records_identical"] is True
    assert repeated["wall_seconds"] == {
        "min": 0.25, "median": 0.375, "p95": 0.5, "max": 0.5, "samples": [0.25, 0.5]
    }

    reordered = {**second, "records": records[::-1]}
    failed = {**first, "returncode": None, "stderr": "timed out", "wall_seconds": 30}
    repeated = summarize_repeats([first, reordered, failed])
    assert repeated["records_identical"] is False
    assert repeated["passed_runs"] == 2
    assert repeated["different_runs"] == [{"run": 2, "records": records[::-1]}]
    assert repeated["failed_runs"][0]["run"] == 3
    assert repeated["failed_runs"][0]["exit_code"] == 2
    assert repeated["wall_seconds"]["max"] == 0.5


def test_scale_output_checks_vehicle_motion_and_uses_simulation_time() -> None:
    stdout = (
        "Initializing simulation complete.\n    Elapsed Wall Clock Time: 0.125\n"
        "MOBILITY_SCALE|t=5|count=6|moving=6|minimum_latitude=39.0009|sum_latitude=234.0054\n"
        "MOBILITY_SCALE|t=35|count=6|moving=6|minimum_latitude=39.0063|sum_latitude=234.0378\n"
        "Simulation complete\n    Elapsed Wall Clock Time: 2.5e-3\n"
    )

    result = analyze_output(stdout, vehicle_count=6)
    assert all(result["checks"].values())
    assert result["engine_seconds"] == 0.0025
    assert analyze_output(stdout, vehicle_count=24)["checks"]["fleet_moving"] is False
    assert analyze_output(stdout.replace("2.5e-3", "2e-"), 6)["checks"]["engine_time_present"] is False


def test_parallel_batch_reports_throughput_only_when_every_run_matches_serial() -> None:
    records = [{"t": 5}, {"t": 35}]
    passed = {"returncode": 0, "stderr": "", "checks": {"complete": True}, "records": records}
    exact = summarize_batch([passed, passed], 0.5, records)
    assert exact["records_match_serial"] is True
    assert exact["runs_per_second"] == 4

    different = {**passed, "records": records[::-1]}
    failed = {**passed, "returncode": None, "stderr": "timed out"}
    partial = summarize_batch([passed, different, failed], 0.5, records)
    assert partial["passed"] == 2
    assert partial["records_match_serial"] is False
    assert partial["runs_per_second"] is None
    assert partial["differences"] == [{"episode": 2, "records": records[::-1]}]
    assert partial["failures"][0]["episode"] == 3


def test_regression_points_to_failed_run_and_parallel_episode() -> None:
    repeat = {"benchmark": {"failed_runs": [{"run": 7}]}}
    assert locate_failure("repeat", repeat) == "$.benchmark.failed_runs[0] (run=7)"

    valid_batch = {"failures": [], "differences": [], "records_match_serial": True}
    valid_group = {"batches": [valid_batch], "records_match_serial": True}
    parallel = {
        "groups": {
            "1": valid_group,
            "2": valid_group,
            "4": {"batches": [valid_batch, {"failures": [{"episode": 8}]}]},
        },
    }
    assert locate_failure("parallel", parallel) == "$.groups.4.batches[1].failures[0] (episode=8)"


def test_regression_distinguishes_auxdata_setup_and_case_failures() -> None:
    assert locate_failure("auxdata", {"passed": False, "setup_error": "missing DLL"}) == "$.setup_error"
    valid = {"passed": True, "checks": {"process_ok": True, "writes_match": True, "reads_match": True}}
    invalid = {"passed": False, "checks": {**valid["checks"], "reads_match": False}}
    report = {
        "passed": False,
        "cases": {"normal": valid, "wrong_type": invalid, "motion_contract": valid},
    }
    assert locate_failure("auxdata", report) == "$.cases.wrong_type.checks.reads_match"
    assert locate_failure(
        "auxdata",
        {"passed": True, "cases": {"normal": valid, "wrong_type": valid, "motion_contract": valid}},
    ) is None


def test_roundtrip_expected_records_preserve_direction_and_reply_order() -> None:
    writes = expected_records("roundtrip", "writes")
    reads = expected_records("roundtrip", "reads")

    assert [record["source"] for record in writes] == ["cpp", "script", "cpp", "script"]
    assert [record["seq"] for record in writes] == [1, 11, 2, 12]
    assert [record["source"] for record in reads] == [
        "script", "cpp", "script", "cpp", "script", "cpp"
    ]
    assert reads[-1] == {
        "t": 2.5,
        "platform": "M0A_AUX_ROUNDTRIP_PROBE",
        "status": "ok",
        "source": "cpp",
        "seq": 12,
    }
    assert [record["source"] for record in expected_records("normal", "reads")] == [
        "cpp", "cpp", "cpp"
    ]


def test_motion_contract_rejects_without_replacing_active_command() -> None:
    cpp_acks = [record for record in MOTION_EXPECTED["acks"] if record["source"] == "cpp"]

    assert [(record["seq"], record["result"], record["reason"]) for record in cpp_acks] == [
        (1, 1, 0),
        (2, 2, 0),
        (1, 3, 1),
        (3, 3, 2),
    ]
    assert [record["active_seq"] for record in cpp_acks] == [1, 2, 2, 2]
    assert [record["route_size"] for record in MOTION_EXPECTED["samples"]] == [3, 1, 3, 3, 3]


def test_machine_readable_motion_contract_keeps_frozen_codes_unique() -> None:
    root = Path(__file__).resolve().parents[1]
    spec = json.loads((root / "protocol" / "m0a_motion_arbitration_spec.json").read_text(encoding="utf-8"))

    assert spec["status"] == "frozen_for_m0b"
    assert spec["sequence"]["rejected_request_consumes_sequence"] is True
    assert spec["enums"]["receipt_result"] == {
        "ACCEPTED": 1,
        "INTERRUPTED_PREVIOUS": 2,
        "REJECTED": 3,
    }
    assert spec["enums"]["reason"]["STALE_SEQUENCE"] == 1
    assert spec["enums"]["reason"]["UNKNOWN_SKILL"] == 2
    for values in spec["enums"].values():
        assert len(values.values()) == len(set(values.values()))


def test_skill_semantics_analysis_requires_tactical_state_changes() -> None:
    records = [
        {"event": "terrain", "profile": "dted", "elev_a": 2100, "elev_b": 2300},
        *[
            {"event": "skill_enter", "skill": skill, "accepted": 1}
            for skill in ("ADVANCE_COVER", "EVADE_NOTCH", "SEARCH_ACTIVE", "EMCON_SILENT")
        ],
        {"event": "sample", "unit": "TANK1", "phase": "initial", "lat": 39.2, "lon": -106.8},
        {
            "event": "sample", "unit": "TANK1", "phase": "advanced", "lat": 39.201,
            "lon": -106.8, "route_size": 3, "speed": 20,
        },
        {"event": "sample", "unit": "AIR1", "phase": "initial", "heading": 0},
        {"event": "sample", "unit": "AIR1", "phase": "notching", "heading": 90},
        {"event": "sample", "unit": "SAM1", "phase": "silent", "sensor_on": 0},
        {
            "event": "sample", "unit": "SAM1", "phase": "active", "sensor_on": 1,
            "active_track_count": 1,
        },
        {"event": "sample", "unit": "SAM1", "phase": "silent_again", "sensor_on": 0},
    ]

    result = analyze_skill_semantics(records, "dted")
    assert result["passed"] is True

    records[-2]["active_track_count"] = 0
    assert analyze_skill_semantics(records, "dted")["checks"]["search_active_enables_search_and_tracks"] is False
