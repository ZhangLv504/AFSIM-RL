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

## 8. 课程训练与 20 局对照（2026-11-30，第二轮）

### 8.1 评估口径修正

首轮用 5 局评估导致误判（随机基线 4/5 只是种子巧合）。本轮统一改为 **20 局（种子 2000–2019）+ Wilson 95% 下界**，并引入**确定性规则基线**（保持航向/高度/速度 + 开雷达 + 可发射即发射）作为「简单规则」对照。

| 对手 | 规则基线（20 局） | Wilson 下界 |
|---|---|---|
| L1 | 6 胜 / 14 负（30%） | 0.146 |
| L2 | 0 胜 / 20 负（0%） | 0.000 |

### 8.2 L1 课程训练结果（两轮各 50k，续训）

| 模型 | 20 局结果 | 胜率 | Wilson 下界 | 均值回报 |
|---|---|---|---|---|
| `ppo_l1_c2`（100k 步） | 17 胜 / 0 负 / 3 超时 | **0.85** | **0.640** | 84.17 |

- 与规则基线同种子对比：**85% vs 30%**，Wilson 下界 0.64 远高于基线 0.30，属显著提升。
- 3 局超时说明策略仍存在保守倾向，但没有输局。
- **L1 的 M2 胜率门已达成**（对简单规则基线）。

### 8.3 L2 迁移与 fine-tune 结果

| 实验 | 20 局结果 |
|---|---|
| L1 模型直接跑 L2 | 0 胜 / 0 负 / 20 超时（全拖延） |
| 从 L1 fine-tune 到 L2（50k） | 0 胜 / 0 负 / 20 超时 |
| 规避半径 15→8 km，规则基线 | 0 胜 / 20 负 |
| 规避 8 km + 引信 10→20 m，规则基线 | 0 胜 / 20 负（全部第 32 步被击落） |

**结论：当前 L2 场景下蓝方不存在可行胜法。** 规则策略不规避必被红方导弹击落；RL 在 50k–100k 步内没有发现规避动作，反而收敛到「拖延到超时（−15）优于交战失败（−100）」的局部最优。这不是训练量问题，而是场景/奖励设计问题。

### 8.4 下一步（L2 专项）

1. **威胁规避塑形**：导弹逼近时按「威胁距离增大」给 PBRS 正奖励，直接引导规避动作；
2. **宏观规避动作**：在动作空间增加「Notch/置尾」宏动作（受掩码约束），降低探索难度；
3. **示范/课程**：用规则规避策略生成示范轨迹做行为克隆或 PPO 预训练；
4. 上述任一方案落地后，需要重新验证「蓝方存在可行胜法」，再谈胜率对比。

## 9. 初始态势随机化与规则基线重测（2026-11-30）

### 9.1 引入动机

排查 `ppo_l2_spec3_300k` 评估结果时发现：此前 `ScenarioRunManager` 仅替换模板中的 `random_seed`，双方初始位置、航向、高度、空速均在 `duel_1v1.txt` 中硬编码，叠加 `Pk=1.0`，导致多种子评估实际退化为少数重复轨迹：

- `formal_pk1_rule_seed31000_100.json`（100 局）：仅 3 种不同事件序列（86 胜全在第 53 步结束）；
- `formal_pk1_model_seed31000_100.json`（100 局）：仅 7 种不同事件序列；
- `eval_spec3_300k_seed36000.json`（20 局）：仅 2 种不同事件序列。

因此，旧 `fixed` 开局下的 100 局评估（79 胜 vs 86 胜）与 Wilson 置信下界不再作为正式统计基线，必须先落实规划 §4.3 / 设计文档 §14.2 的参数化随机初始化。

### 9.2 交付与采样范围

- 新增 `afsim_rl/scenario/initial_conditions.py`：定义 `design` 档位（`random.Random(seed)` 确定性采样：初始间距 45–95 km、相对方位 0–360°、双方航向扰动 ±30°、高度 4000–10000 m、空速 220–320 m/s）与 `fixed` 档位（保留模板原始几何，用于复现旧实验）。
- 更新 `ScenarioRunManager`、`AfsimAirCombatEnv`（默认 `fixed` 保持 M1 工具脚本兼容，启用 `design` 时写入 `<run_dir>/initial_conditions.json` 并通过 `reset` 的 `info["initial_conditions"]` 返回，不进入 36 维策略观测）。
- 更新 `make_env.py`、`train_ppo.py`、`evaluate.py`、`rule_baseline.py`：默认 `--init-profile design`，并在评估 JSON 中输出 `init_profile`、`distinct_event_sequences` 与每局压缩 `initial_conditions`；`evaluate.py` 将 `crashed`/`out_of_bounds` 统一计入 `losses`。
- 真引擎核对（种子 40000–40004）：首帧观测高度、速度、航向及首探距离/ATA 均与采样值一致，`mission.stderr.log` 全为 0 B。

### 9.3 随机化规则基线重测（种子 40000–40019，20 局）

| 对手 / 配置 | `init_profile` | 胜/负/平 | 胜率 | Wilson 95% 下界 | `distinct_event_sequences` | 均值回报 |
|---|---|---:|---:|---:|---:|---:|
| L1 `notch`（默认 150 km） | `design` | 10 / 0 / 10 | 0.50 | 0.2993 | 17 | 39.918 |
| L2 `notch`（默认 150 km） | `design` | 7 / 0 / 13 | 0.35 | 0.1812 | 17 | 21.681 |
| L2 `notch`（`--fire-range-km 30`） | `design` | 7 / 0 / 13 | 0.35 | 0.1812 | 17 | 23.519 |
| L2 `notch` 回归（33000–33001，2 局） | `fixed` | 2 / 0 / 0 | 1.00 | 0.3424 | 1 | 101.952 |

按初始距离分层（L2 `notch`，`design` 档位 20 局）：

- `45–60 km`（4 局）：0 胜 / 0 负 / 4 平；默认配置每局均在首步射出 2 枚（`mean_blue_fire=2.00`），而 `--fire-range-km 30` 下因红方立即发射迫使蓝方持续 Notch 无法靠近到 30 km 内，蓝方开火为 `0.00`；
- `60–75 km`（3 局）：默认配置 0 胜 / 3 平（`mean_blue_fire=3.33`），`--fire-range-km 30` 1 胜 / 2 平（`mean_blue_fire=2.67`）；
- `75–95 km`（13 局）：默认配置 7 胜 / 6 平（`mean_blue_fire=3.23`），`--fire-range-km 30` 6 胜 / 7 平（`mean_blue_fire=1.23`）。

### 9.4 关键观察与后续动作

1. **旧 100 局（79/86）作废为历史固定开局对照**，后续所有课程训练与基线比较均以 `design` 随机开局为准。
2. **近距弹包线与 150 km 发射掩码错配**：当前模板导弹 `RL_SRM_IR_MISSILE` 最大飞行时间 120 s，而蓝方发射掩码上限为 150 km；在 45–95 km 随机开局下过早发射会把 2 枚在飞槽位占满 120 s，导致近距窗口无弹可射（`--fire-range-km 30` 减少无效发射后均值回报从 21.681 提升到 23.519）。
3. **下一步**：在 `design` 随机开局下按 L0/L1 → L2 课程重新训练，并评审补全发射掩码（航迹新鲜度 `<= 2 s` 与离轴角/有效射程约束，同步升版 spec v4）。

## 10. spec v4 发射包线掩码与奖励微调（2026-12-01）

### 10.1 变更摘要

- **插件与场景（spec v4）**：`RlBridgePlugin.cpp` 将 `HELLO.spec_version` 升为 `4`；`BuildActionMask()` 收紧 `fire_one(14)` 合法条件为「新鲜航迹 `<= 2 s` + 距离 `<= 40 km`（`fire_max_range`）+ 离轴角 `|ATA| <= 60°`（`fire_max_off_boresight`）」，与 `duel_1v1.txt` 同步配置；`OnStep()` 新增 `WEAPON_PRESSURE` 事件（我方导弹以正三维接近率首次进入目标 `8 km` 压迫半径时触发，每发至多一次）。
- **奖励微调（`air_combat_reward.py`）**：`C_AMMO` / `C_MISS` 从 `-0.5 / -0.5` 调至 `-0.1 / -0.1`；`C_TIME_UP` 从 `-15` 加重到 `-45`；`WEAPON_PRESSURE` 给 `+2.0`（触发压迫但脱靶的净奖励 `+1.8`，未触发压迫脱靶 `-0.2`）；`threat_safety` 改用 `danger * closure`，来袭弹飞离时势能立即归零。
- **协议与探针同步**：同步 `protocol/obs_action_spec.json` 与 `protocol/wire_protocol.md` 至 spec v4；将 `tools/check_m1_env.py` 原越界探针同步为 `run_boundary_shield_probe()`（兼容 30 km 边界盾与掩码投影，`projections=25`、`min_boundary_norm=0.353807`，全套探针通过）。

### 10.2 真引擎验证与随机化规则基线（种子 40000–40019，20 局）

- `verify_spec4.py`（`design` 档位）：验证 `> 40 km` 禁射、`<= 40 km` 且 `|ATA| <= 60°` / 新鲜航迹放行、`> 60°` 或过期禁射，以及 L0/L2 下 `WEAPON_PRESSURE` 每弹仅触发一次；近期 70 个运行目录 `mission.stderr.log` 全为 0 B。

| 对手 / 策略 | `init_profile` | 胜/负/平 | 胜率 | Wilson 95% 下界 | `distinct_event_sequences` | 均值回报 | `blue_pressure_eps` |
|---|---|---:|---:|---:|---:|---:|---:|
| L1 `notch` | `design` | 9 / 0 / 11 | 0.45 | 0.2582 | 17 | 21.615 | 9 |
| L2 `notch` | `design` | 5 / 0 / 15 | 0.25 | 0.1119 | 17 | -8.564 | 9 |
| L2 `pursuit` | `design` | 0 / 12 / 8 | 0.00 | 0.0000 | 20 | -78.711 | 16 |

### 10.3 下一步

在 `design` 随机开局 + spec v4 下按 **L0 → L1 → L2** 顺序重启课程训练，再用独立未见随机种子与 `spec4_rule_*` 基线对照。

## 11. 中距弹校准与边界盾锁存修复（2026-12-01）

### 11.1 问题定位

按 §10.3 启动 C0（L0 靶机，`design` 45–95 km 随机开局，100k 步）后，20 局评估（种子 40000–40019）为 **0 胜 / 0 负 / 20 平、蓝方 0 次开火**（25k/50k/75k 检查点同样全 0 胜）。排查定位出两个底层问题：

1. **导弹包线与 45–95 km 开局错配**：`duel_1v1.txt` 原导弹为近距弹量级（`188 lbm`、推力 `5.1 s`、`cd 1.0–2.0`），真实有效射程仅 ~15–22 km；`RulePolicy("pursuit")` 打不动弹的 L0 靶机（40 km 掩码）仅 **3 / 1 / 16（15%）**，冷启动随机 PPO 在 45–95 km 几乎碰不到有效发射窗口。
2. **边界盾 1 步滞后震荡越界**：L0 `pursuit` 种子 `40003` 在第 264 步触发 `OUT_OF_BOUNDS`。原因为 `WSF_AIR_MOVER` 转向指令存在 1 步生效延迟，当飞机近似垂直冲向边界时，每步重选向心投影最大的航向会在 `-45°` 与 `+45°` 之间交替震荡，导致航向锁死在 `203.7° ↔ 207.3°` 直至出界。

### 11.2 修改内容

- **边界盾方向锁存（`RlBridgePlugin.cpp`）**：`SimulationExtension` 新增 `mBoundaryTurnDir`；进入 30 km 安全带且向外飞时锁存初次选定的极端回转方向（`-45°` 或 `+45°`），直到航向转回战场内部（`currentProjection >= 0` 或退出安全带）才解除。
- **公开中距弹量级校准（`duel_1v1.txt` & 协议）**：保持平台/气动标识符不变，按 7 英寸超音速中距弹公开量级调整气动与动力参数（`total_mass 335 lbm`、`fuel_mass 115 lbm`、`specific_impulse 250 sec`、`thrust 3200 lbf`、`thrust_duration 9.0 sec`、`reference_area 0.267 ft2`、阻力系数 `cd 0.24–0.65`），并将蓝方 `fire_max_range` 对齐红方的 **60 km**（同步更新 `RlBridgePlugin.cpp` 默认值、`obs_action_spec.json`、`wire_protocol.md`、`test_scenario.py`）。
- **训练可观测性（`train_ppo.py`）**：用 `VecMonitor` 包装 `SubprocVecEnv`，后续训练可直接记录 `rollout/ep_rew_mean` 与 `ep_len_mean`。

### 11.3 校准前后 20 局规则基线对比（`design` 档位，种子 40000–40019）

| 对手 / 策略 | 校准前（近距弹 + 40 km）胜/负/平（胜率） | 校准后（中距弹 + 60 km）胜/负/平（胜率） | 校准后 Wilson 下界 | `distinct_event_sequences` | 校准后均值回报 | 开火 / 压迫局数 |
|---|---|---|---:|---:|---:|---:|
| L0 `pursuit` | 3 / 1 / 16（0.15，含 1 局越界） | **17 / 0 / 3（0.85）** | 0.6396 | 18 | 82.504 | 17 / 17 |
| L1 `notch` | 9 / 0 / 11（0.45） | **18 / 0 / 2（0.90）** | 0.6990 | 20 | 91.850 | 18 / 18 |
| L2 `notch` | 5 / 0 / 15（0.25） | **17 / 0 / 3（0.85）** | 0.6396 | 20 | 84.596 | 18 / 18 |
| L2 `pursuit` | 0 / 12 / 8（0.00） | **1 / 19 / 0（0.05）** | 0.0089 | 20 | -90.137 | 17 / 12 |

- 种子 `40003` 专项复核：第 159 步进入安全带后连续锁存 `+45°` 平滑转回战场内部，最小边界余量 `22.47 km`，再无震荡或越界。
- `tools.check_m1_env` 全部通过（`projections=25`、`min_boundary_norm=0.353807`）；近期 85 个运行目录 `mission.stderr.log` 全为 0 B。
- 校准后 L0 `pursuit` 达到 85% 且 L2 `notch`（85%）与 `L2 pursuit`（5%）形成清晰技能区分度，待用户确认后即可基于校准环境重新评估/启动 C0 → C1 → C2 训练。
