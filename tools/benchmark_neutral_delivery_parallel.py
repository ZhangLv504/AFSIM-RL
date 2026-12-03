"""Measure local AFSIM Gym throughput, working sets, and serial trace equivalence."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import sys
import time
from collections.abc import Callable, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
from functools import partial
from pathlib import Path
from subprocess import Popen
from tempfile import mkdtemp

from afsim_rl.env.neutral_delivery_env import (
    DEFAULT_MISSION,
    DEFAULT_PLUGIN_DIR,
    PROJECT_ROOT,
    AfsimNeutralDeliveryEnv,
    DeliveryCase,
)
from tools.benchmark_neutral_delivery import TWO_STOP_BEND, evaluate_policy, rule_action
from tools.v3_m0a_mobility_parallel import MEMORY_INTERVAL_SECONDS, WorkingSetSampler, windows_working_set_reader
from tools.v3_m0a_spike1 import summarize_timings

STATE_PREFIX = b"NEUTRAL_DELIVERY state "
PATH_PREFIX = b"NEUTRAL_DELIVERY_PATH "


def run_episode(
    seed: int, *, mission: Path, plugin_dir: Path, run_root: Path, sampler: WorkingSetSampler,
    case: DeliveryCase = DeliveryCase(),
) -> dict:
    process: Popen[str] | None = None

    def observe(started: Popen[str]) -> None:
        nonlocal process
        process = started
        sampler.track(started)

    env = AfsimNeutralDeliveryEnv(
        mission=mission, plugin_dir=plugin_dir, run_root=run_root, observe_process=observe, **asdict(case)
    )
    try:
        with env:
            episode, = evaluate_policy(env, partial(rule_action, delivery_case=case), [seed])["episodes"]
        episode["engine_exit_code"] = process.returncode if process else None
        if episode["engine_exit_code"] != 0:
            episode.update(outcome="engine_error", error=f"Mission exited with {episode['engine_exit_code']!r}")
        return episode
    except (OSError, RuntimeError) as error:
        return {
            "seed": seed,
            "outcome": "engine_error",
            "error": str(error),
            "engine_exit_code": process.returncode if process else None,
            "run_directory": str(env.last_run.directory) if env.last_run else None,
        }


def verify_engine_trace(episode: dict) -> None:
    if episode["outcome"] != "delivered":
        return
    directory = Path(episode["run_directory"])
    try:
        stderr = (directory / "mission.stderr.log").read_bytes()
        stdout = (directory / "mission.stdout.log").read_bytes().splitlines()
        frames = [line for line in stdout if line.startswith(STATE_PREFIX)]
        if stderr.strip() or len(frames) != episode["steps"] + 1:
            raise ValueError("nonempty engine stderr or incomplete reset/step trace")
        if episode.get("target_bend_at_m") is not None:
            path_frames = [line for line in stdout if line.startswith(PATH_PREFIX)]
            if len(path_frames) != len(frames) or not episode["entered_second_leg"] or not episode["progress_is_monotone"]:
                raise ValueError("incomplete bend trace or inconsistent route progress")
            frames.extend(path_frames)
        episode["trace_sha256"] = hashlib.sha256(b"\n".join(frames)).hexdigest()
    except (OSError, ValueError) as error:
        episode.update(outcome="invalid_trace", error=str(error))


def run_batch(
    seeds: Sequence[int],
    width: int,
    run_root: Path,
    mission: Path,
    plugin_dir: Path,
    read_working_set: Callable[[int], int],
    *,
    case: DeliveryCase = DeliveryCase(),
) -> dict:
    sampler = WorkingSetSampler(read_working_set, coordinator_pid=os.getpid())
    worker = partial(run_episode, mission=mission, plugin_dir=plugin_dir, run_root=run_root, sampler=sampler, case=case)
    with sampler:
        started = time.perf_counter()
        with ThreadPoolExecutor(max_workers=width) as executor:
            episodes = list(executor.map(worker, seeds))
        elapsed = time.perf_counter() - started
    for episode in episodes:
        verify_engine_trace(episode)
    valid = [episode for episode in episodes if episode["outcome"] == "delivered"]
    step_count = sum(episode["steps"] for episode in valid)
    return {
        "wall_seconds": elapsed,
        "attempted": len(episodes),
        "delivered": len(valid),
        "failed": len(episodes) - len(valid),
        "verified_steps": step_count,
        "steps_per_second": step_count / elapsed,
        "memory": sampler.summary(len(seeds), width),
        "episodes": episodes,
    }


def compare_serial(batch: dict, reference: dict[int, str]) -> list[int]:
    return [
        episode["seed"]
        for episode in batch["episodes"]
        if episode.get("trace_sha256") is None or episode["trace_sha256"] != reference.get(episode["seed"])
    ]


def summarize_group(batches: list[dict], serial_rate: float) -> dict:
    attempts = sum(batch["attempted"] for batch in batches)
    failures = sum(batch["failed"] for batch in batches)
    rates = summarize_timings([batch["steps_per_second"] for batch in batches])
    mission_peaks = [batch["memory"]["peak_working_set_bytes"] for batch in batches if batch["memory"]["complete"]]
    combined_peaks = [
        batch["memory"]["peak_combined_working_set_bytes"] for batch in batches if batch["memory"]["combined_complete"]
    ]
    return {
        "attempted": attempts,
        "failed": failures,
        "failure_rate": failures / attempts,
        "steps_per_second": rates,
        "median_speedup": rates["median"] / serial_rate if serial_rate else None,
        "peak_mission_working_set_bytes": max(mission_peaks, default=None),
        "peak_combined_working_set_bytes": max(combined_peaks, default=None),
        "trace_matches_serial": all(not batch["different_from_serial_seeds"] for batch in batches),
        "memory_complete": all(batch["memory"]["combined_complete"] for batch in batches),
        "batches": batches,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, nargs="+", default=[1, 2, 4])
    parser.add_argument("--two-stop-bend", action="store_true", help="Use the bend with ordered stops at 20 m and 60 m.")
    parser.add_argument("--episodes", type=int, default=32, help="Number of episodes in each batch.")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--seed", type=int, default=4000)
    parser.add_argument("--mission", type=Path, default=DEFAULT_MISSION)
    parser.add_argument("--plugin-dir", type=Path, default=DEFAULT_PLUGIN_DIR)
    parser.add_argument("--out-dir", type=Path, default=PROJECT_ROOT / "workspace" / "neutral_delivery" / "throughput")
    args = parser.parse_args()
    widths = sorted(args.workers)
    if widths[0] != 1 or len(set(widths)) != len(widths):
        parser.error("workers must be distinct positive integers and include 1")
    if args.episodes < max(widths) or args.rounds < 1 or args.seed < 0:
        parser.error("episodes must cover all workers, rounds must be positive, and seed must be nonnegative")
    if sys.platform != "win32":
        parser.error("the working set sampler requires Windows")
    if not args.mission.is_file() or not (args.plugin_dir / "wsf_neutral_delivery.dll").is_file():
        parser.error("the AFSIM SDK mission and neutral delivery Release plugin are required")

    args.out_dir.mkdir(parents=True, exist_ok=True)
    output = Path(mkdtemp(prefix="run-", dir=args.out_dir.resolve()))
    summary = output / "summary.json"
    seeds = list(range(args.seed, args.seed + args.episodes))
    case = TWO_STOP_BEND if args.two_stop_bend else DeliveryCase()
    read_working_set = windows_working_set_reader()
    batches: dict[int, list[dict]] = {width: [] for width in widths}
    reference = {}
    print(f"summary={summary}", flush=True)
    for round_index in range(args.rounds):
        offset = round_index % len(widths)
        for width in widths[offset:] + widths[:offset]:
            run_root = output / f"round-{round_index + 1}" / f"workers-{width}"
            batch = run_batch(seeds, width, run_root, args.mission, args.plugin_dir, read_working_set, case=case)
            if round_index == 0 and width == 1:
                reference = {
                    episode["seed"]: episode["trace_sha256"] for episode in batch["episodes"] if "trace_sha256" in episode
                }
            batch["round"] = round_index + 1
            batch["different_from_serial_seeds"] = compare_serial(batch, reference)
            batches[width].append(batch)
            print(
                f"round={round_index + 1} workers={width} delivered={batch['delivered']}/{batch['attempted']} "
                f"steps_per_second={batch['steps_per_second']:.2f} "
                f"memory_complete={batch['memory']['combined_complete']}",
                flush=True,
            )

    serial_rate = summarize_timings([batch["steps_per_second"] for batch in batches[1]])["median"]
    groups = {width: summarize_group(group, serial_rate) for width, group in batches.items()}
    valid_widths = [
        width for width, group in groups.items()
        if group["failed"] == 0 and group["trace_matches_serial"] and group["memory_complete"]
    ]
    report = {
        "machine": {
            "system": platform.system(),
            "logical_cpus": os.cpu_count(),
            "python_version": platform.python_version(),
        },
        "mission": str(args.mission.resolve()),
        "plugin_dir": str(args.plugin_dir.resolve()),
        "delivery_case": asdict(case),
        "seeds": seeds,
        "rounds": args.rounds,
        "timing_scope": "verified delivered Gym steps per wall second, including reset and mission shutdown",
        "memory_metric": "sampled sum of Python coordinator and active mission working sets",
        "memory_target_interval_seconds": MEMORY_INTERVAL_SECONDS,
        "serial_trace_sha256": reference,
        "groups": groups,
        "fastest_verified_width": max(valid_widths, key=lambda width: groups[width]["steps_per_second"]["median"])
        if 1 in valid_widths else None,
        "passed": len(valid_widths) == len(widths),
    }
    summary.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0 if report["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
