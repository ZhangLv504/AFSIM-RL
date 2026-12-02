"""测量固定路线场景中，无武装地面载具数量和仿真耗时的关系。"""

from __future__ import annotations

import argparse
import json
import math
import re
from collections.abc import Callable
from pathlib import Path
from subprocess import Popen
from tempfile import TemporaryDirectory
from typing import Any

from tools.v3_m0a_spike1 import (
    parse_records,
    probe_exit_code,
    run_mission,
    summarize_repeats,
    summarize_timings,
)


MARKER = "MOBILITY_SCALE|"
SAMPLE_TIMES = (5, 35)
SIM_COMPLETE_TIME = re.compile(
    r"^Simulation complete[ \t]*\r?\n"
    r"[ \t]*Elapsed Wall Clock Time:[ \t]*(\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)[ \t]*\r?$",
    re.MULTILINE,
)


def render_scenario(vehicle_count: int) -> str:
    """生成只包含沿固定路点等速行驶的地面载具场景。"""

    setup = """
end_time 40 sec
multi_threading false
random_seed 1

platform_type TEST_VEHICLE WSF_PLATFORM
   mover WSF_GROUND_MOVER
      update_interval 0.1 sec
      maximum_speed 30 m/s
   end_mover
end_platform_type
"""
    vehicles = []
    for index in range(vehicle_count):
        longitude = 1.0 + index * 0.0002
        vehicles.append(f"""
platform vehicle_{index} TEST_VEHICLE
   route
      position 39.000000n {longitude:.6f}e speed 20 m/s
      position 39.010000n {longitude:.6f}e speed 20 m/s
   end_route
end_platform
""")
    sampling = """
script void SampleFleet()
   int count = WsfSimulation.PlatformCount();
   int moving = 0;
   double minimumLatitude = 90;
   double sumLatitude = 0;
   for (int i = 0; i < count; i = i + 1)
   {
      WsfPlatform vehicle = WsfSimulation.PlatformEntry(i);
      if (vehicle.Speed() > 0.0) moving = moving + 1;
      double latitude = vehicle.Latitude();
      if (latitude < minimumLatitude) minimumLatitude = latitude;
      sumLatitude = sumLatitude + latitude;
   }
   writeln("MOBILITY_SCALE|t=", TIME_NOW, "|count=", count, "|moving=", moving,
           "|minimum_latitude=", minimumLatitude, "|sum_latitude=", sumLatitude);
end_script
"""
    events = "".join(
        f"\nexecute at_time {time} sec absolute\n   SampleFleet();\nend_execute\n"
        for time in SAMPLE_TIMES
    )
    return setup + "".join(vehicles) + sampling + events


def analyze_output(stdout: str, vehicle_count: int) -> dict[str, Any]:
    records = parse_records(stdout, MARKER)
    elapsed_match = SIM_COMPLETE_TIME.search(stdout)
    elapsed = float(elapsed_match[1]) if elapsed_match else None
    snapshots_complete = [record.get("t") for record in records] == list(SAMPLE_TIMES)
    fleet_moving = (
        snapshots_complete
        and all(record.get("count") == record.get("moving") == vehicle_count for record in records)
        and all(isinstance(record.get("minimum_latitude"), (int, float)) for record in records)
        and all(isinstance(record.get("sum_latitude"), (int, float)) for record in records)
        and 39 < records[0]["minimum_latitude"] < records[1]["minimum_latitude"]
        and 39 * vehicle_count < records[0]["sum_latitude"] < records[1]["sum_latitude"]
    )
    return {
        "records": records,
        "engine_seconds": elapsed,
        "checks": {
            "snapshots_complete": snapshots_complete,
            "fleet_moving": fleet_moving,
            "engine_time_present": elapsed is not None and math.isfinite(elapsed) and elapsed >= 0,
        },
    }


def run_case(
    mission: Path,
    scenario: Path,
    cwd: Path,
    *,
    timeout: float,
    vehicle_count: int,
    observe_process: Callable[[Popen[str]], None] | None = None,
) -> dict[str, Any]:
    code, stdout, stderr, wall = run_mission(mission, scenario, cwd, timeout, observe_process=observe_process)
    result = {"returncode": code, "stderr": stderr, "wall_seconds": wall}
    result.update(analyze_output(stdout, vehicle_count))
    if probe_exit_code(result):
        result["stdout_tail"] = stdout[-4000:]
    return result


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--counts", nargs="+", type=int, default=[6, 24, 96])
    parser.add_argument("--repeat", type=int, default=20, help="每组串行运行次数")
    parser.add_argument("--mission", type=Path, default=root / "afsim2.9en" / "bin" / "mission.exe")
    parser.add_argument("--out", type=Path, default=root / "workspace" / "v3_m0a" / "mobility_scale_benchmark.json")
    parser.add_argument("--timeout", type=float, default=30.0, help="单次进程超时，单位秒")
    args = parser.parse_args()
    counts = args.counts
    if min(counts) < 1 or len(set(counts)) != len(counts):
        parser.error("--counts 需要互不重复的正整数")
    if args.repeat < 1 or args.timeout <= 0 or not math.isfinite(args.timeout):
        parser.error("--repeat 需要正整数，--timeout 需要有限正数")

    out = args.out.resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    mission = args.mission.resolve()
    runs: dict[int, list[dict[str, Any]]] = {count: [] for count in counts}
    with TemporaryDirectory(prefix="mobility-scale-", dir=out.parent) as directory:
        cwd = Path(directory)
        scenarios = {count: cwd / f"vehicles_{count}.txt" for count in counts}
        for count, scenario in scenarios.items():
            scenario.write_text(render_scenario(count), encoding="utf-8")
        # 轮换组顺序，使每组都能在一轮中的不同位置运行。
        for repeat in range(args.repeat):
            offset = repeat % len(counts)
            for count in counts[offset:] + counts[:offset]:
                runs[count].append(
                    run_case(mission, scenarios[count], cwd, timeout=args.timeout, vehicle_count=count)
                )

    groups = {}
    for count, group_runs in runs.items():
        summary = summarize_repeats(group_runs)
        summary["engine_seconds"] = summarize_timings(
            [run["engine_seconds"] for run in group_runs if probe_exit_code(run) == 0]
        )
        summary["reference_records"] = group_runs[0]["records"]
        groups[count] = summary
        print(
            f"vehicles={count} passed={summary['passed_runs']}/{summary['attempts']} "
            f"records_identical={summary['records_identical']}"
        )
    report = {"mission": str(mission), "scenario_seconds": 40, "seed": 1, "groups": groups}
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"out={out}")
    return 0 if all(group["records_identical"] for group in groups.values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
