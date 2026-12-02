"""测量独立二维数值网格的读取、求和和分配开销。"""

from __future__ import annotations

import argparse
import json
import platform
import statistics
import time
import tracemalloc
from functools import partial
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import numpy as np
from numpy.lib import format as npy_format


NPY_VERSION = (1, 0)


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


def read_and_sum_chunked(path: Path, size: int, expected_sum: int, chunk_rows: int) -> tuple[float, float]:
    started = time.perf_counter()
    total = 0.0
    sum_seconds = 0.0
    with path.open("rb") as source:
        version = npy_format.read_magic(source)
        if version != NPY_VERSION:
            raise ValueError(f"{path.name}: expected NPY {NPY_VERSION}, found {version}")
        shape, fortran_order, dtype = npy_format.read_array_header_1_0(source)
        if shape != (size, size) or fortran_order or dtype != np.float32:
            raise ValueError(f"{path.name}: expected a row-major ({size}, {size}) float32 grid")
        read_seconds = time.perf_counter() - started

        for row in range(0, size, chunk_rows):
            count = min(chunk_rows, size - row) * size
            started = time.perf_counter()
            chunk = np.fromfile(source, dtype=dtype, count=count)
            read_seconds += time.perf_counter() - started
            if chunk.size != count:
                raise ValueError(f"{path.name}: short read at row {row} ({chunk.size} of {count} values)")

            started = time.perf_counter()
            total += float(chunk.sum(dtype=np.float64))
            sum_seconds += time.perf_counter() - started
            # Release this buffer before allocating the next block.
            del chunk

    if total != expected_sum:
        raise ValueError(f"{path.name}: sum={total}, expected {expected_sum}")
    return read_seconds, sum_seconds


def measure_grid(path: Path, size: int, repeat: int, chunk_rows: int | None = None) -> dict[str, Any]:
    grid = np.empty((size, size), dtype=np.float32)
    grid[:] = np.arange(size, dtype=np.int64) % 256
    array_bytes = grid.nbytes
    with path.open("wb") as output:
        npy_format.write_array(output, grid, version=NPY_VERSION, allow_pickle=False)
    del grid
    expected_sum = size * sum(column % 256 for column in range(size))

    methods = {"full": partial(read_and_sum, path, size, expected_sum)}
    minimum_bytes = {"full": array_bytes}
    if chunk_rows is not None:
        methods["chunked"] = partial(read_and_sum_chunked, path, size, expected_sum, chunk_rows)
        minimum_bytes["chunked"] = min(chunk_rows, size) * size * np.dtype(np.float32).itemsize

    for run in methods.values():
        run()
    timings = {method: [] for method in methods}
    for iteration in range(repeat):
        order = methods if iteration % 2 == 0 else reversed(methods)
        for method in order:
            started = time.perf_counter()
            read_seconds, sum_seconds = methods[method]()
            timings[method].append((read_seconds, sum_seconds, time.perf_counter() - started))

    summaries = {}
    for method, run in methods.items():
        tracemalloc.start()
        try:
            run()
            _, peak_bytes = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        if peak_bytes < minimum_bytes[method]:
            raise RuntimeError(f"{path.name}: {method} allocation trace missed the data buffer")

        read_samples, sum_samples, total_samples = zip(*timings[method])
        samples_by_field = {
            "read_seconds": read_samples,
            "sum_seconds": sum_samples,
            "total_seconds": total_samples,
        }
        summaries[method] = {
            field: {"median": statistics.median(samples), "samples": samples}
            for field, samples in samples_by_field.items()
        }
        summaries[method]["peak_traced_bytes"] = peak_bytes

    group = {
        "shape": [size, size],
        "array_bytes": array_bytes,
        "file_bytes": path.stat().st_size,
        "expected_sum": expected_sum,
        **summaries["full"],
    }
    if "chunked" in summaries:
        group["chunked"] = summaries["chunked"]
    return group


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sizes", nargs="+", type=int, default=[256, 1024, 4096], help="正方形网格的边长")
    parser.add_argument("--repeat", type=int, default=20, help="预热后每个尺寸的计时次数")
    parser.add_argument("--chunk-rows", type=int, help="附加分块读取对照，每块的最大行数")
    parser.add_argument("--out", type=Path, help="输出路径，默认按是否分块对照写入不同报告")
    args = parser.parse_args()
    if min(args.sizes) < 1 or len(set(args.sizes)) != len(args.sizes) or args.repeat < 1:
        parser.error("尺寸需要互不重复的正整数，计时次数需要正整数")
    if args.chunk_rows is not None and args.chunk_rows < 1:
        parser.error("--chunk-rows 需要正整数")

    report_name = "grid_chunk_comparison.json" if args.chunk_rows is not None else "grid_benchmark.json"
    out = (args.out or root / "workspace" / "v3_m0a" / report_name).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    groups = {}
    report = {
        "python_version": platform.python_version(),
        "numpy_version": np.__version__,
        "dtype": "float32",
        "accumulation_dtype": "float64",
        "run_counts": {"warmup": 1, "timed": args.repeat, "allocation_trace": 1},
        "groups": groups,
    }
    if args.chunk_rows is not None:
        report["chunk_rows"] = args.chunk_rows

    with TemporaryDirectory(prefix="grid-benchmark-", dir=out.parent) as directory:
        work_dir = Path(directory)
        for size in args.sizes:
            group = measure_grid(work_dir / f"grid-{size}.npy", size, args.repeat, args.chunk_rows)
            groups[size] = group
            methods = [("full", group)]
            if "chunked" in group:
                methods.append(("chunked", group["chunked"]))
            for method, stats in methods:
                print(
                    f"grid={size}x{size} method={method} "
                    f"read_ms={stats['read_seconds']['median'] * 1000:.3f} "
                    f"sum_ms={stats['sum_seconds']['median'] * 1000:.3f} "
                    f"total_ms={stats['total_seconds']['median'] * 1000:.3f} "
                    f"peak_traced_mib={stats['peak_traced_bytes'] / (1024 ** 2):.3f}",
                    flush=True,
                )
        pending_report = work_dir / "report.json"
        pending_report.write_text(json.dumps(report, indent=2), encoding="utf-8")
        pending_report.replace(out)
    print(f"out={out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
