# M2 第一切片：并行采样、训练入口与 ONNX 一致性

| 项目 | 内容 |
|---|---|
| 日期 | 2026-11-30 |
| 范围 | `SubprocVecEnv` 并行采样 + `MaskablePPO` 训练入口 + 多种子评估 + ONNX 导出/校验 |
| 状态 | **链路打通（冒烟级）**；M2 验收门尚未达成 |
| 上游 | `Doc/AFSIM强化学习环境建设规划.md` §8 M2 |

## 1. 环境基线（本机实测）

| 组件 | 版本 |
|---|---|
| Python | 3.12.7（`.venv`） |
| PyTorch | 2.15.0+cpu（`--index-url https://download.pytorch.org/whl/cpu`） |
| stable-baselines3 | 2.9.2 |
| sb3-contrib | 2.9.2 |
| onnx | 1.23.2 |
| onnxruntime | 1.32.0 |

安装命令见 `requirements-m2.txt` / `pyproject.toml` 的 `train` 可选依赖组。

## 2. 交付物

| 路径 | 内容 |
|---|---|
| `afsim_rl/train/make_env.py` | 按对手档位生成场景变体（`workspace/scenarios/duel_1v1_<level>.txt`）并提供可序列化的环境工厂 |
| `afsim_rl/train/train_ppo.py` | `SubprocVecEnv` + `MaskablePPO` 训练入口，参数化对手档位/并行数/步数/种子 |
| `afsim_rl/train/evaluate.py` | 多种子评估，输出胜/负/平、回报、步数与事件 |
| `afsim_rl/inference/export_onnx.py` | 只导出 actor 前向：输入 `obs` + `action_mask`，输出 masked `action_logits` |
| `afsim_rl/inference/check_onnx.py` | 逐样本比较 torch 与 onnxruntime，判定阈值 `1e-5` 且动作零不一致 |
| `afsim_rl/scenario/run_manager.py` | 修复 `random_seed 0` 被引擎拒绝（统一取 `max(1, seed)`） |
| `RlBridgePlugin.cpp` | `opponent_mode l0` 时对手不开火（L0 = 纯靶机） |

## 3. 冒烟结果

训练：

```text
python -m afsim_rl.train.train_ppo --opponent l1 --n-envs 2 --total-steps 1024 --max-steps 100
→ 30 updates, saved model: workspace/m2/smoke_l1.zip
```

ONNX 一致性（50 个随机样本）：

```json
{
  "samples": 50,
  "max_abs_diff": 3.725290298461914e-08,
  "action_mismatch": 0,
  "atol": 1e-05,
  "passed": true
}
```

评估（`--episodes 2`，仅验证脚本，不作为结论）：

```json
{ "opponent": "l1", "wins": 2, "losses": 0, "draws": 0, "win_rate": 1.0, "mean_return": 105.245 }
```

## 4. 未达成的 M2 验收门

| 门 | 状态 |
|---|---|
| 5 个未见评估种子上对 L1/L2 胜率显著高于随机与规则基线 | **未做**：当前仅 2 局冒烟，模型只训练 1024 步，未收敛 |
| 硬违规（越界/坠毁/无效发射）为 0 | **未统计**：评估脚本尚未聚合该类事件 |
| ONNX 与 PyTorch 连续 100 步动作完全一致、logits 误差 < 1e-5 | 数值一致性已验证（50 样本）；**100 步轨迹级对比未做** |

## 5. 已知限制

1. 每个 episode 结束都要重启 `mission.exe`（约 0.3–0.5 s），并行数受端口与 CPU 限制，实际吞吐需在长训练中统计。
2. 训练期未关闭 `.evt`/`.aer`（当前场景本就不产出这些文件），但 `mission.stdout.log` 仍全量写入。
3. 评估未实现 Wilson 区间与胜负置信度；M2 收尾时必须补。
4. ONNX 使用 TorchScript 旧导出器（`dynamo=False`），避免额外安装 `onnxscript`；升级 torch 时需复核。

## 6. 回退

删除 `afsim_rl/train/`、`afsim_rl/inference/` 与 `requirements-m2.txt`，并回退 `run_manager.py` 的种子修正即可回到 M1 状态；场景与插件改动向下兼容（`opponent_mode` 缺省仍是原行为）。
