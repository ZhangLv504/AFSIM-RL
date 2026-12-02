"""测量独立二维数值网格的读取、求和和分配开销。"""

from __future__ import annotations

import argparse
import json
import platform
import statistics
import time
import tracemalloc
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import numpy as np


def read_and_sum(path: Path, size: int, expected_sum: int) -> tuple[float, float]:
    started = time.perf_counter()
    grid = np.load(path, allow_pickle=False)
    loaded = time.perf_counter()
    total = grid.sum(dtype=np.float64)
    finished = time.perf_counter()

    if grid.shape != (size, size) or grid.dtype != np.float32 or total != expected_sum:
        raise ValueError(
            f"{path.name}: shape={grid.shape}, dtype={grid.dtype}, sum={total}. "
            f"expected shape=({size}, {size}), dtype=float32, sum={expected_sum}"
        )
    return loaded - started, finished - loaded


def measure_grid(path: Path, size: int, repeat: int) -> dict[str, Any]:
    grid = np.empty((size, size), dtype=np.float32)
    grid[:] = np.arange(size, dtype=np.int64) % 256
    array_bytes = grid.nbytes
    np.save(path, grid, allow_pickle=False)
    del grid
    expected_sum = size * sum(column % 256 for column in range(size))

    read_and_sum(path, size, expected_sum)
    timings = [read_and_sum(path, size, expected_sum) for _ in range(repeat)]
    read_seconds, sum_seconds = zip(*timings)

    tracemalloc.start()
    try:
        read_and_sum(path, size, expected_sum)
        _, peak_bytes = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()
    if peak_bytes < array_bytes:
        raise RuntimeError(f"{path.name}: allocation trace did not cover the grid ({peak_bytes} < {array_bytes})")

    return {
        "shape": [size, size],
        "array_bytes": array_bytes,
        "file_bytes": path.stat().st_size,
        "expected_sum": expected_sum,
        "read_seconds": {"median": statistics.median(read_seconds), "samples": read_seconds},
        "sum_seconds": {"median": statistics.median(sum_seconds), "samples": sum_seconds},
        "peak_traced_bytes": peak_bytes,
    }


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sizes", nargs="+", type=int, default=[256, 1024, 4096], help="正方形网格的边长")
    parser.add_argument("--repeat", type=int, default=20, help="预热后每个尺寸的计时次数")
    parser.add_argument("--out", type=Path, default=root / "workspace" / "v3_m0a" / "grid_benchmark.json")
    args = parser.parse_args()
    if min(args.sizes) < 1 or len(set(args.sizes)) != len(args.sizes) or args.repeat < 1:
        parser.error("尺寸需要互不重复的正整数，计时次数需要正整数")

    out = args.out.resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix="grid-benchmark-", dir=out.parent) as directory:
        groups = {}
        for size in args.sizes:
            group = measure_grid(Path(directory) / f"grid-{size}.npy", size, args.repeat)
            groups[size] = group
            print(
                f"grid={size}x{size} read_ms={group['read_seconds']['median'] * 1000:.3f} "
                f"sum_ms={group['sum_seconds']['median'] * 1000:.3f} "
                f"peak_traced_mib={group['peak_traced_bytes'] / (1024 ** 2):.3f}",
                flush=True,
            )

    report = {
        "python_version": platform.python_version(),
        "numpy_version": np.__version__,
        "dtype": "float32",
        "accumulation_dtype": "float64",
        "run_counts": {"warmup": 1, "timed": args.repeat, "allocation_trace": 1},
        "groups": groups,
    }
    out.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"out={out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
