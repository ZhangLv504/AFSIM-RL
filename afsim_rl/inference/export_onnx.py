"""把 MaskablePPO 策略导出为 ONNX（输入 obs + action_mask，输出 masked logits）。

用法示例::

    .\\.venv\\Scripts\\python.exe -m afsim_rl.inference.export_onnx --model workspace/m2/smoke_l1.zip
"""

from __future__ import annotations

import argparse
from pathlib import Path

import torch
from sb3_contrib import MaskablePPO


class MaskablePolicyOnnx(torch.nn.Module):
    """只含 actor 前向的包装器；mask 语义与 SB3-contrib 保持一致。"""

    def __init__(self, policy: torch.nn.Module) -> None:
        super().__init__()
        self.policy = policy

    def forward(self, obs: torch.Tensor, action_masks: torch.Tensor) -> torch.Tensor:
        features = self.policy.extract_features(obs)
        latent_pi = self.policy.mlp_extractor.forward_actor(features)
        logits = self.policy.action_net(latent_pi)
        masks = action_masks.bool()
        return logits.masked_fill(~masks, torch.finfo(logits.dtype).min)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Export a MaskablePPO policy to ONNX")
    parser.add_argument("--model", required=True, help="SB3 模型 zip 路径")
    parser.add_argument("--out", default="", help="输出路径，默认与模型同名 .onnx")
    parser.add_argument("--obs-dim", type=int, default=36)
    parser.add_argument("--action-dim", type=int, default=15)
    return parser.parse_args()


def export(model_path: str, out_path: str, obs_dim: int, action_dim: int) -> Path:
    """导出 ONNX 并返回输出路径。"""
    model = MaskablePPO.load(model_path, device="cpu")
    wrapper = MaskablePolicyOnnx(model.policy).eval()

    dummy_obs = torch.zeros(1, obs_dim, dtype=torch.float32)
    dummy_mask = torch.ones(1, action_dim, dtype=torch.float32)
    target = Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)

    with torch.no_grad():
        torch.onnx.export(
            wrapper,
            (dummy_obs, dummy_mask),
            str(target),
            input_names=["obs", "action_mask"],
            output_names=["action_logits"],
            dynamic_axes={
                "obs": {0: "batch"},
                "action_mask": {0: "batch"},
                "action_logits": {0: "batch"},
            },
            opset_version=17,
            dynamo=False,
        )
    return target


def main() -> int:
    args = parse_args()
    default_out = str(Path(args.model).with_suffix(".onnx"))
    out = export(args.model, args.out or default_out, args.obs_dim, args.action_dim)
    print(f"exported: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
