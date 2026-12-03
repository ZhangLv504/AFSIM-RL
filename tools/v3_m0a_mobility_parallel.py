"""比较无武装地面场景多进程运行的吞吐、采样一致性和内存开销。"""

from __future__ import annotations

import argparse
import ctypes
import json
import math
import sys
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from ctypes import wintypes
from functools import partial
from pathlib import Path
from subprocess import Popen
from tempfile import TemporaryDirectory
from threading import Event, Lock, Thread
from typing import Any

from tools.v3_m0a_mobility_scale import render_scenario, run_case
from tools.v3_m0a_spike1 import probe_exit_code, summarize_timings


MEMORY_INTERVAL_SECONDS = 0.01


def windows_working_set_reader() -> Callable[[int], int]:
    class ProcessMemoryCounters(ctypes.Structure):
        _fields_ = [
            ("cb", wintypes.DWORD),
            ("PageFaultCount", wintypes.DWORD),
            ("PeakWorkingSetSize", ctypes.c_size_t),
            ("WorkingSetSize", ctypes.c_size_t),
            ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
            ("QuotaPagedPoolUsage", ctypes.c_size_t),
            ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
            ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
            ("PagefileUsage", ctypes.c_size_t),
            ("PeakPagefileUsage", ctypes.c_size_t),
        ]

    kernel32 = ctypes.WinDLL("kernel32")
    kernel32.OpenProcess.argtypes = (wintypes.DWORD, wintypes.BOOL, wintypes.DWORD)
    kernel32.OpenProcess.restype = wintypes.HANDLE
    kernel32.K32GetProcessMemoryInfo.argtypes = (
        wintypes.HANDLE, ctypes.POINTER(ProcessMemoryCounters), wintypes.DWORD,
    )
    kernel32.K32GetProcessMemoryInfo.restype = wintypes.BOOL
    kernel32.CloseHandle.argtypes = (wintypes.HANDLE,)
    kernel32.CloseHandle.restype = wintypes.BOOL
    query_limited_information = 0x1000

    def read(pid: int) -> int:
        handle = kernel32.OpenProcess(query_limited_information, False, pid)
        if not handle:
            return 0
        try:
            size = ctypes.sizeof(ProcessMemoryCounters)
            counters = ProcessMemoryCounters(cb=size)
            if kernel32.K32GetProcessMemoryInfo(handle, ctypes.byref(counters), size):
                return counters.WorkingSetSize
            return 0
        finally:
            kernel32.CloseHandle(handle)

    return read


class WorkingSetSampler:
    def __init__(self, read_working_set: Callable[[int], int], *, coordinator_pid: int | None = None) -> None:
        self.read_working_set = read_working_set
        self.coordinator_pid = coordinator_pid
        self.active_processes: dict[Popen[str], bool] = {}
        self.lock = Lock()
        self.stop = Event()
        self.thread = Thread(target=self.collect)
        self.sample_count = 0
        self.sampled_processes = 0
        self.max_simultaneous_samples = 0
        self.peak_working_set_bytes = 0
        self.coordinator_sample_count = 0
        self.peak_combined_working_set_bytes = 0

    def __enter__(self) -> WorkingSetSampler:
        self.thread.start()
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.stop.set()
        self.thread.join()

    def track(self, process: Popen[str]) -> None:
        with self.lock:
            self.active_processes[process] = False

    def collect(self) -> None:
        while not self.stop.wait(MEMORY_INTERVAL_SECONDS):
            total_bytes = 0
            process_count = 0
            with self.lock:
                for process, sampled in list(self.active_processes.items()):
                    if process.poll() is not None:
                        del self.active_processes[process]
                        continue
                    working_set = self.read_working_set(process.pid)
                    if working_set > 0:
                        total_bytes += working_set
                        process_count += 1
                        if not sampled:
                            self.active_processes[process] = True
                            self.sampled_processes += 1
            if process_count:
                self.sample_count += 1
                self.max_simultaneous_samples = max(self.max_simultaneous_samples, process_count)
                self.peak_working_set_bytes = max(self.peak_working_set_bytes, total_bytes)
                if self.coordinator_pid is not None:
                    coordinator_bytes = self.read_working_set(self.coordinator_pid)
                    if coordinator_bytes > 0:
                        self.coordinator_sample_count += 1
                        self.peak_combined_working_set_bytes = max(
                            self.peak_combined_working_set_bytes, total_bytes + coordinator_bytes
                        )

    def summary(self, episodes: int, width: int) -> dict[str, Any]:
        result = {
            "complete": self.sampled_processes == episodes and self.max_simultaneous_samples == width,
            "sample_count": self.sample_count,
            "sampled_processes": self.sampled_processes,
            "max_simultaneous_samples": self.max_simultaneous_samples,
            "peak_working_set_bytes": self.peak_working_set_bytes if self.sample_count else None,
        }
        if self.coordinator_pid is not None:
            result["coordinator_sample_count"] = self.coordinator_sample_count
            result["combined_complete"] = result["complete"] and self.coordinator_sample_count == self.sample_count
            result["peak_combined_working_set_bytes"] = (
                self.peak_combined_working_set_bytes if self.coordinator_sample_count else None
            )
        return result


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
    parser.add_argument("--out", type=Path, help="输出路径，默认按是否采样内存写入不同报告")
    parser.add_argument("--timeout", type=float, default=30.0, help="单次进程超时，单位秒")
    parser.add_argument("--measure-memory", action="store_true", help="采样各批仿真进程的工作集峰值，仅限 Windows")
    args = parser.parse_args()
    widths = args.workers
    if 1 not in widths or min(widths) < 1 or len(set(widths)) != len(widths):
        parser.error("--workers 需要互不重复的正整数，并包含 1")
    if args.vehicles < 1 or args.rounds < 1 or args.episodes < max(widths):
        parser.error("--vehicles 和 --rounds 需要正整数，--episodes 至少为最大并发数")
    if args.timeout <= 0 or not math.isfinite(args.timeout):
        parser.error("--timeout 需要有限正数")
    if args.measure_memory and sys.platform != "win32":
        parser.error("--measure-memory 仅支持 Windows")

    report_name = "mobility_parallel_memory.json" if args.measure_memory else "mobility_parallel_benchmark.json"
    out = (args.out or root / "workspace" / "v3_m0a" / report_name).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    mission = args.mission.resolve()
    read_working_set = windows_working_set_reader() if args.measure_memory else None
    batches: dict[int, list[tuple[list[dict[str, Any]], float, dict[str, Any] | None]]] = {
        width: [] for width in widths
    }
    with TemporaryDirectory(prefix="mobility-parallel-", dir=out.parent) as directory:
        work_root = Path(directory)
        scenario = work_root / "vehicles.txt"
        scenario.write_text(render_scenario(args.vehicles), encoding="utf-8")
        run_dirs = [work_root / f"episode_{index}" for index in range(args.episodes)]
        for cwd in run_dirs:
            cwd.mkdir()
        for round_index in range(args.rounds):
            # 每轮轮换并发组的执行顺序，减少固定顺序带来的测量偏差。
            offset = round_index % len(widths)
            for width in widths[offset:] + widths[:offset]:
                sampler = WorkingSetSampler(read_working_set) if read_working_set is not None else None
                run_episode = partial(
                    run_case, mission, scenario, timeout=args.timeout, vehicle_count=args.vehicles,
                    observe_process=sampler.track if sampler is not None else None,
                )
                with sampler if sampler is not None else nullcontext():
                    started = time.perf_counter()
                    with ThreadPoolExecutor(max_workers=width) as executor:
                        results = list(executor.map(run_episode, run_dirs))
                    elapsed = time.perf_counter() - started
                memory = sampler.summary(args.episodes, width) if sampler is not None else None
                batches[width].append((results, elapsed, memory))
                passed = sum(probe_exit_code(run) == 0 for run in results)
                print(
                    f"round={round_index + 1} workers={width} passed={passed}/{args.episodes} "
                    f"wall_seconds={elapsed:.3f}",
                    flush=True,
                )

    first_serial = batches[1][0][0][0]
    serial_records = first_serial["records"] if probe_exit_code(first_serial) == 0 else None
    groups = {}
    memory_complete = True
    for width, group_batches in batches.items():
        summaries = []
        for runs, elapsed, memory in group_batches:
            batch = summarize_batch(runs, elapsed, serial_records)
            if memory is not None:
                batch["memory"] = memory
            summaries.append(batch)
        rates = [batch["runs_per_second"] for batch in summaries if batch["runs_per_second"] is not None]
        groups[width] = {
            "records_match_serial": all(batch["records_match_serial"] for batch in summaries),
            "runs_per_second": summarize_timings(rates),
            "batches": summaries,
        }
        if args.measure_memory:
            valid = [
                batch for batch in summaries if batch["records_match_serial"] and batch["memory"]["complete"]
            ]
            memory_complete = memory_complete and len(valid) == len(summaries)
            groups[width]["wall_seconds"] = summarize_timings([batch["wall_seconds"] for batch in valid])
            groups[width]["peak_working_set_bytes"] = summarize_timings(
                [batch["memory"]["peak_working_set_bytes"] for batch in valid]
            )
    report = {
        "mission": str(mission),
        "vehicles": args.vehicles,
        "episodes_per_batch": args.episodes,
        "serial_reference_records": serial_records,
        "groups": groups,
    }
    if args.measure_memory:
        report["memory_measurement"] = {
            "complete": memory_complete,
            "target_interval_seconds": MEMORY_INTERVAL_SECONDS,
            "metric": "sampled_sum_of_mission_process_working_sets",
        }
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"out={out}")
    return 0 if memory_complete and all(group["records_match_serial"] for group in groups.values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
