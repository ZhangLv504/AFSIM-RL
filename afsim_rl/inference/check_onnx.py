"""ONNX 与 PyTorch 策略的数值一致性校验（M2 硬门禁）。

用法示例::

    .\\.venv\\Scripts\\python.exe -m afsim_rl.inference.check_onnx --model workspace/m2/smoke_l1.zip
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch
from sb3_contrib import MaskablePPO

from afsim_rl.inference.export_onnx import MaskablePolicyOnnx


def check(
    model_path: str,
    onnx_path: str,
    samples: int = 100,
    obs_dim: int = 36,
    action_dim: int = 15,
    atol: float = 1e-5,
) -> dict[str, object]:
    """逐样本比较 torch 与 onnxruntime 的 masked logits。"""
    model = MaskablePPO.load(model_path, device="cpu")
    wrapper = MaskablePolicyOnnx(model.policy).eval()
    session = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])

    rng = np.random.default_rng(0)
    max_abs_diff = 0.0
    action_mismatch = 0
    for _ in range(samples):
        obs = rng.uniform(-1.0, 1.0, size=(1, obs_dim)).astype(np.float32)
        mask = (rng.random((1, action_dim)) > 0.3).astype(np.float32)
        mask[0, 13] = 1.0  # 始终保留一个合法动作，避免全 mask 的边界

        with torch.no_grad():
            torch_logits = wrapper(torch.from_numpy(obs), torch.from_numpy(mask)).numpy()
        onnx_logits = session.run(None, {"obs": obs, "action_mask": mask})[0]

        max_abs_diff = max(max_abs_diff, float(np.abs(torch_logits - onnx_logits).max()))
        if int(np.argmax(torch_logits)) != int(np.argmax(onnx_logits)):
            action_mismatch += 1

    return {
        "samples": samples,
        "max_abs_diff": max_abs_diff,
        "action_mismatch": action_mismatch,
        "atol": atol,
        "passed": (max_abs_diff < atol) and (action_mismatch == 0),
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Check ONNX vs PyTorch policy consistency")
    parser.add_argument("--model", required=True)
    parser.add_argument("--onnx", default="")
    parser.add_argument("--samples", type=int, default=100)
    parser.add_argument("--out", default="")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    onnx_path = args.onnx or str(Path(args.model).with_suffix(".onnx"))
    report = check(args.model, onnx_path, samples=args.samples)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
