"""比较无武装地面场景多进程运行的吞吐和采样一致性。"""

from __future__ import annotations

import argparse
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from tools.v3_m0a_mobility_scale import render_scenario, run_case
from tools.v3_m0a_spike1 import probe_exit_code, summarize_timings


def summarize_batch(
    runs: list[dict[str, Any]], elapsed: float, serial_records: list[dict[str, Any]] | None
) -> dict[str, Any]:
    passed = 0
    failures = []
    differences = []
    for index, run in enumerate(runs, start=1):
        exit_code = probe_exit_code(run)
        if exit_code:
            failures.append({"episode": index, "exit_code": exit_code, "result": run})
            continue
        passed += 1
        if serial_records is not None and run["records"] != serial_records:
            differences.append({"episode": index, "records": run["records"]})

    matches = serial_records is not None and not failures and not differences
    return {
        "episodes": len(runs),
        "passed": passed,
        "wall_seconds": elapsed,
        "runs_per_second": len(runs) / elapsed if matches else None,
        "records_match_serial": matches,
        "failures": failures,
        "differences": differences,
    }


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", nargs="+", type=int, default=[1, 2, 4], help="各组并发进程数，包含串行基准 1")
    parser.add_argument("--vehicles", type=int, default=96)
    parser.add_argument("--episodes", type=int, default=24, help="每批实际启动的进程数")
    parser.add_argument("--rounds", type=int, default=3, help="每组测量的批次数")
    parser.add_argument("--mission", type=Path, default=root / "afsim2.9en" / "bin" / "mission.exe")
    parser.add_argument("--out", type=Path, default=root / "workspace" / "v3_m0a" / "mobility_parallel_benchmark.json")
    parser.add_argument("--timeout", type=float, default=30.0, help="单次进程超时，单位秒")
    args = parser.parse_args()
    widths = args.workers
    if 1 not in widths or min(widths) < 1 or len(set(widths)) != len(widths):
        parser.error("--workers 需要互不重复的正整数，并包含 1")
    if args.vehicles < 1 or args.rounds < 1 or args.episodes < max(widths):
        parser.error("--vehicles 和 --rounds 需要正整数，--episodes 至少为最大并发数")
    if args.timeout <= 0 or not math.isfinite(args.timeout):
        parser.error("--timeout 需要有限正数")

    out = args.out.resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    mission = args.mission.resolve()
    batches: dict[int, list[tuple[list[dict[str, Any]], float]]] = {width: [] for width in widths}
    with TemporaryDirectory(prefix="mobility-parallel-", dir=out.parent) as directory:
        work_root = Path(directory)
        scenario = work_root / "vehicles.txt"
        scenario.write_text(render_scenario(args.vehicles), encoding="utf-8")
        run_dirs = [work_root / f"episode_{index}" for index in range(args.episodes)]
        for cwd in run_dirs:
            cwd.mkdir()
        run_episode = partial(run_case, mission, scenario, timeout=args.timeout, vehicle_count=args.vehicles)
        for round_index in range(args.rounds):
            # 每轮轮换并发组的执行顺序，减少固定顺序带来的测量偏差。
            offset = round_index % len(widths)
            for width in widths[offset:] + widths[:offset]:
                started = time.perf_counter()
                with ThreadPoolExecutor(max_workers=width) as executor:
                    results = list(executor.map(run_episode, run_dirs))
                elapsed = time.perf_counter() - started
                batches[width].append((results, elapsed))
                passed = sum(probe_exit_code(run) == 0 for run in results)
                print(
                    f"round={round_index + 1} workers={width} passed={passed}/{args.episodes} "
                    f"wall_seconds={elapsed:.3f}",
                    flush=True,
                )

    first_serial = batches[1][0][0][0]
    serial_records = first_serial["records"] if probe_exit_code(first_serial) == 0 else None
    groups = {}
    for width, group_batches in batches.items():
        summaries = [summarize_batch(runs, elapsed, serial_records) for runs, elapsed in group_batches]
        rates = [batch["runs_per_second"] for batch in summaries if batch["runs_per_second"] is not None]
        groups[width] = {
            "records_match_serial": all(batch["records_match_serial"] for batch in summaries),
            "runs_per_second": summarize_timings(rates),
            "batches": summaries,
        }
    report = {
        "mission": str(mission),
        "vehicles": args.vehicles,
        "episodes_per_batch": args.episodes,
        "serial_reference_records": serial_records,
        "groups": groups,
    }
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"out={out}")
    return 0 if all(group["records_match_serial"] for group in groups.values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
