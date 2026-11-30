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

## 7. 首轮训练与基线对比（2026-11-30）

### 7.1 奖励实现修正

首轮训练发现奖励实现与设计文档 §6 不一致：旧实现是 `track +0.05/步`、`step -0.01/步`、无超时罚分，训练策略学会拖延不交战（超时无代价）。已按设计文档重写：

| 项 | 实现 |
|---|---|
| 势函数 | `Φ = 2.5·track_quality + 1.5·angle_advantage + 1.0·energy_advantage`，裁剪到 `|Φ| ≤ 5` |
| PBRS | `shaping = γ·Φ(s_next) − Φ(s_prev)`，`γ=0.99`；`terminated` 时强置 `Φ(s_next)=0` |
| 弹药成本 | 每次发射 `-0.5`，脱靶再 `-0.5` |
| 时间成本 | 每步 `-0.005` |
| 超时 | `time_up=True` 时追加 `-15`，`outcome="time_up"` |
| 终局 | `ENEMY_KILLED +100` / `OWN_KILLED`/`CRASHED`/`OUT_OF_BOUNDS` `-100` |

`pytest tests` 更新为 12 项，全部通过。

### 7.2 训练结果（每轮 50k 步、4 路并行、120 步上限）

| 对手 | 训练策略胜率 | 随机合法动作基线胜率 | 均值回报（策略 / 基线） | 硬违规 |
|---|---|---|---|---|
| L1 | 4/5（0.8） | 4/5（0.8） | 78.31 / 105.6 级别 | 两种均 0 |
| L2 | 0/5（0.0） | 0/5（0.0） | -19.03 / -19.4 级别 | 两种均 0 |

- L1 下策略与随机基线持平：随机动作也能先手发射并命中，说明 L1 场景对蓝方过于友好，无法区分策略优劣。
- L2 下两者均全超时：红方 Notch 规避后蓝方导弹难以命中，50k 步不足以学到发射时机与包线控制。
- 训练收敛指标：L2 的 `explained_variance` 0.993、`value_loss` 4.34，说明价值函数已拟合，但策略仍停留在「不交战」的局部最优。

### 7.3 结论与下一步

**M2 验收门未达成**：没有出现「学习策略胜率显著高于随机与规则基线」。下一步按优先级：

1. **课程学习**：先 L0 学会发射与命中，再迁到 L1/L2（规划 §8 M2 原本就要求 L0→L1→L2）；
2. **奖励再平衡**：提高命中/击杀激励或加大超时罚分，避免「拖延优于交战」；
3. **场景可学性**：评估 L2 下蓝方是否具备可行胜法（导弹包线、规避半径、初始距离），必要时调整场景参数并升版 `spec_version`；
4. **评估样本**：扩到 20–30 局并用 Wilson 区间判断显著性，当前 5 局噪声过大。
