import json
import sys
from pathlib import Path

import pytest

from tools import v3_m0a_neutral_behavior as neutral_behavior


@pytest.mark.parametrize(
    ("exit_code", "stdout", "stderr", "failure_stage"),
    [
        (1, "x" * 1200 + "\nERROR: invalid input\n", "", "process"),
        (None, "", "Could not start the simulator\n", "process"),
        (0, "", "", "checks"),
    ],
)
def test_report_identifies_failure_stage(tmp_path, monkeypatch, capsys, exit_code, stdout, stderr, failure_stage):
    summary = tmp_path / "report" / "summary.json"
    monkeypatch.setattr(
        sys,
        "argv",
        ["neutral_behavior", "--out-dir", str(tmp_path / "runs"), "--out", str(summary)],
    )
    monkeypatch.setattr(neutral_behavior, "run_mission", lambda *_args: (exit_code, stdout, stderr, 0.0))

    assert neutral_behavior.main() == 2
    report = json.loads(summary.read_text(encoding="utf-8"))
    assert report["passed"] is False
    assert report["exit_code"] == exit_code
    assert report["failure_stage"] == failure_stage
    assert Path(report["stdout"]).read_text(encoding="utf-8") == stdout
    assert Path(report["stderr"]).read_text(encoding="utf-8") == stderr
    printed = capsys.readouterr().out
    assert f"failure_stage={failure_stage}" in printed

    if failure_stage == "process":
        assert report["checks"] == {"process_ok": False}
        stream, diagnostic_end = ("stdout", "ERROR: invalid input") if stdout else ("stderr", stderr.strip())
        excerpt = report["process_diagnostics"][stream]
        assert len(excerpt) <= 1000
        assert excerpt.endswith(diagnostic_end)
        assert diagnostic_end in printed
    else:
        assert report["checks"]["process_ok"] is True
        assert report["checks"]["samples_complete"] is False
        assert report["process_diagnostics"] == {}
