# AFSIM 1v1 空战强化学习设计文档

| 项目 | 内容 |
|---|---|
| 文档版本 | v1.0 |
| 编制日期 | 2026-11-28 |
| 文档状态 | 设计基线，待随 M0 探针校准 |
| 上游规划 | `Doc/AFSIM强化学习环境建设规划.md` v2.0 |
| 首期场景 | 1v1 空战对抗，蓝方学习，红方课程对手 |
| 仿真基线 | AFSIM 2.9.0，`WSF_AIR_MOVER` |
| 决策周期 | 默认 `Δt = 1.0 s`，可配置 `0.5 s ~ 2.0 s` |
| 单局上限 | `max_steps = 300` |
| 目标读者 | RL 算法、C++ 插件、Python 环境、测试与评估人员 |

---

## 0. 文档定位

本文是 **强化学习设计文档**，不替代 v2.0 总规划。总规划回答“为什么这样建设、分几个阶段”；本文回答“智能体如何定义、观测与动作如何编码、奖励如何计算、训练与评估如何验收”。

本文的设计默认与 v2.0 保持一致：

- 直接使用 C++ `wsf_rl_bridge.dll` 做 step 级在线闭环；
- 首期只做 1v1 空战，不做多智能体；
- 蓝方为学习智能体，红方为课程对手；
- 训练态使用 `mission.exe -es`，展示态使用 `-rt`；
- 所有观测、动作、掩码与归一化以 `protocol/obs_action_spec.json` 为单一事实源；
- 模型以 `model_bundle/` 交付，支持 Python / Java / C++ ONNX Runtime。

---

## 1. 设计摘要

本设计采用 **POMDP + 离散宏动作 + 动作掩码 + 势函数奖励塑形 + MaskablePPO** 的组合。

### 1.1 核心选择

| 设计项 | 选择 | 理由 |
|---|---|---|
| 决策模型 | POMDP | 智能体只能看到传感器航迹，不应直接读取真值 |
| 观测 | 36 维 `float32` 定长向量 | 足以表达 1v1 态势，便于跨语言部署 |
| 动作 | `MultiDiscrete([5, 3, 3, 2, 2])` | 离散宏动作稳定、易掩码、易解释 |
| 掩码 | 分支级布尔掩码，总长 15 | 与 MaskablePPO 的 `action_masks` 对齐 |
| 奖励 | 终局稀疏奖励 + 势函数塑形 + 弹药/时间成本 | 兼顾学习效率与策略不变性 |
| 算法 | `sb3-contrib` 的 `MaskablePPO` | 原生支持 MultiDiscrete 与动作掩码 |
| 并行 | `SubprocVecEnv`，每 worker 一个 mission 进程 | Windows 下隔离性好，避免 GIL 与端口冲突 |
| 终止 | 胜负/坠毁/越界为 `terminated`，超时/IPC 异常为 `truncated` | 语义清晰，便于评估 |
| 交付 | ONNX + spec + metadata | 跨 Python/Java/C++ 通用 |

### 1.2 非目标

- 不在首期实现 2v2 / NvM 多智能体；
- 不在首期实现 6DOF 气动模型；
- 不使用 LLM 进入训练采样闭环；
- 不使用 UCI/ActiveMQ/HLA；
- 不把 Cesium 展示链路放入训练阻塞路径；
- 不将 AFSIM 引擎、插件、场景、轨迹或模型上传公共环境。

---

## 2. 设计假设与边界

### 2.1 场景假设

| 假设 | 说明 |
|---|---|
| 战场范围 | 150 km × 150 km，中心为原点 |
| 初始间距 | 45 km ~ 95 km |
| 初始高度 | 4,000 m ~ 10,000 m |
| 初始空速 | 220 m/s ~ 320 m/s |
| 高度边界 | 1,000 m ~ 14,000 m |
| 速度边界 | 180 m/s ~ 420 m/s |
| 单机导弹 | 默认 4 枚中距弹 |
| 在飞导弹上限 | 默认 2 枚 |
| 雷达 | 前向视场，开关可控 |
| 对手 | L0 靶机 / L1 追踪机 / L2 规则战术机 / L3 策略池 |
| 训练侧 | 蓝方学习；红方由课程策略驱动 |

### 2.2 设计边界

1. **首期只控制蓝方。** 红方由固定规则或冻结策略驱动；M4 才引入双侧自博弈。
2. **首期使用 `WSF_AIR_MOVER`。** 它单步快、控制接口直接，适合高吞吐采样。后续可替换为 `WSF_P6DOF_MOVER`，但必须升版 `spec_version` 并重新评估。
3. **首期使用离散动作。** 连续动作空间留到动作掩码、奖励与训练基线稳定之后再评估。
4. **首期不启用实时态势推流。** 训练态关闭 `.evt`、`.aer` 和遥测，减少 I/O；插件仍通过 observer 在内存中捕获原子事件。
5. **首期不依赖 AfsimLangGraph，且对其只读。** 场景由独立参数化模板生成，避免上游未提交改动和默认射手污染；`AfsimLangGraph/` 仅作借鉴源，由其他项目维护并在别处修改，本项目不得增删改其中任何文件（M4 适配器也只读其产物）。

---

## 3. MDP / POMDP 形式化

### 3.1 状态、观测与动作

设真实仿真状态为 \(s_t\)，智能体观测为 \(o_t\)，动作为 \(a_t\)，决策周期为 \(\Delta t\)。

```text
s_t  = 仿真内部完整状态（平台、传感器、武器、航迹、环境）
o_t  = f_obs(s_t) ∈ R^36
a_t  = (Δψ, Δh, Δv, radar, fire) ∈ A
s_{t+1} ~ P(· | s_t, a_t)
r_t  = R(s_t, a_t, s_{t+1})
```

由于 \(o_t\) 只包含本机状态与传感器航迹，不包含对手真值，因此这是一个 **POMDP**。训练时允许在 `info` 中提供真值对照字段，但不得进入策略输入。

### 3.2 Episode 定义

```text
reset(seed):
  1. 由 seed 采样初始条件
  2. 生成 scenario.json 与 main.txt
  3. 分配端口与唯一 run_dir
  4. 启动 mission.exe -es
  5. 插件连接、握手、发送首个 OBS
  6. 返回 o_0, info

step(a_t):
  1. Python 发送 ACT 帧
  2. 插件应用动作
  3. 仿真推进 Δt
  4. 插件采集 o_{t+1}、事件、mask
  5. Python 计算 r_t、terminated、truncated
  6. 返回 o_{t+1}, r_t, terminated, truncated, info
```

### 3.3 折扣与时间尺度

- 折扣因子 \(\gamma = 0.99\)；
- 决策周期 \(\Delta t = 1.0 s\)；
- 单局上限 300 步，对应 300 秒交战窗口；
- 若 M0 实测单步开销过高，可优先调整为 `Δt = 2.0 s`，不改变观测/动作定义。

### 3.4 关键约定

1. `step_idx` 从 0 开始，单调递增；插件必须拒绝重复或倒退的 `step_idx`。
2. 每个 episode 使用独立 `mission.exe` 进程，不复用仿真内存状态。
3. 所有随机性必须来自 `seed`，包括场景采样、AFSIM 随机种子与训练侧采样。
4. 训练态 `multi_threading false`，避免并行更新引入时序不确定性。

---

## 4. 观测设计

### 4.1 设计原则

1. **固定维度、固定顺序。** 任何字段增删必须升版 `spec_version`。
2. **归一化到有界区间。** 连续量使用 `[0, 1]` 或 `[-1, 1]`；角度使用 `(sin, cos)`。
3. **不泄漏真值。** 策略输入只使用本机状态与传感器航迹；真值仅用于评估、调试或 Critic 特权信息。
4. **缺失值可区分。** 无航迹、无威胁时使用 `active=0` 与零填充，不用 `NaN`。
5. **单位固定。** 距离米、速度米/秒、角度弧度、时间秒；协议中显式声明。

### 4.2 36 维观测向量

| 索引 | 字段 | 维度 | 范围 | 来源 / 说明 |
|---|---|---:|---|---|
| 0 | `own_x_norm` | 1 | [-1, 1] | 局部切平面 ENU 相对战场中心东向 $x$ / 75 km（`R_{ECEF->ENU}`） |
| 1 | `own_y_norm` | 1 | [-1, 1] | 局部切平面 ENU 相对战场中心北向 $y$ / 75 km（`R_{ECEF->ENU}`） |
| 2 | `own_alt_norm` | 1 | [0, 1] | 高度 / 14,000 m |
| 3 | `own_speed_norm` | 1 | [0, 1] | 空速 / 420 m/s |
| 4 | `own_sin_heading` | 1 | [-1, 1] | 航向角 sin |
| 5 | `own_cos_heading` | 1 | [-1, 1] | 航向角 cos |
| 6 | `own_pitch_norm` | 1 | [-1, 1] | 俯仰/爬升角 / 90° |
| 7 | `own_roll_norm` | 1 | [-1, 1] | 横滚角 / 180° |
| 8 | `own_fuel_ratio` | 1 | [0, 1] | 剩余燃油比例 |
| 9 | `own_ammo_ratio` | 1 | [0, 1] | 剩余导弹 / 初始导弹 |
| 10 | `own_radar_on` | 1 | {0,1} | 雷达开关 |
| 11 | `own_cooldown_norm` | 1 | [0, 1] | 发射冷却剩余 / 最大冷却 |
| 12 | `own_in_flight_ratio` | 1 | [0, 1] | 在飞导弹数 / 2 |
| 13 | `own_warning` | 1 | {0,1} | 告警标志（来自 RWR/ESM 或传感器被锁定告警，M0 标定具体来源） |
| 14 | `track_has` | 1 | {0,1} | 是否存在主目标航迹 |
| 15 | `track_range_norm` | 1 | [0, 1] | 目标距离 / 150 km |
| 16 | `track_sin_ata` | 1 | [-1, 1] | 天线偏离角 $\text{ATA} = \operatorname{wrap}(\beta_{\text{LOS}} - \psi_{\text{own}})$ 的 sin |
| 17 | `track_cos_ata` | 1 | [-1, 1] | 同上 cos |
| 18 | `track_sin_aa` | 1 | [-1, 1] | 目标进入角 $\text{AA} = \operatorname{wrap}(\operatorname{atan2}(r_E, r_N) - \psi_{\text{tgt}})$ 的 sin（尾追=0，迎头=±π） |
| 19 | `track_cos_aa` | 1 | [-1, 1] | 同上 cos |
| 20 | `track_delta_alt_norm` | 1 | [-1, 1] | 高度差 / 10,000 m |
| 21 | `track_closure_norm` | 1 | [-1, 1] | 接近率 / 600 m/s |
| 22 | `track_target_speed_norm` | 1 | [0, 1] | 目标估计速度 / 420 m/s |
| 23 | `track_age_norm` | 1 | [0, 1] | 航迹龄期 / 10 s |
| 24 | `threat1_active` | 1 | {0,1} | 最近威胁是否存在（限定距自机 $\le 25\text{ km}$ 逼近告警近似；若未建真实 MAWS 须在 spec 标 `source: approximated`） |
| 25 | `threat1_range_norm` | 1 | [0, 1] | 来袭距离 / 100 km |
| 26 | `threat1_sin_bearing` | 1 | [-1, 1] | **自机机头相对方位** $\operatorname{wrap}(\beta_{\text{threat}} - \psi_{\text{own}})$ 的 sin（保持 $SE(2)$ 对称性） |
| 27 | `threat1_cos_bearing` | 1 | [-1, 1] | 同上 cos |
| 28 | `threat1_closure_norm` | 1 | [-1, 1] | 威胁接近率 / 600 m/s |
| 29 | `threat2_active` | 1 | {0,1} | 第二威胁是否存在 |
| 30 | `threat2_range_norm` | 1 | [0, 1] | 来袭距离 / 100 km |
| 31 | `threat2_sin_bearing` | 1 | [-1, 1] | **自机机头相对方位** $\operatorname{wrap}(\beta_{\text{threat}} - \psi_{\text{own}})$ 的 sin |
| 32 | `threat2_cos_bearing` | 1 | [-1, 1] | 同上 cos |
| 33 | `threat2_closure_norm` | 1 | [-1, 1] | 威胁接近率 / 600 m/s |
| 34 | `remaining_steps_ratio` | 1 | [0, 1] | `(max_steps - step_idx) / max_steps` |
| 35 | `boundary_distance_norm` | 1 | [0, 1] | 距最近战场边界 / 75 km |

合计：**36 维 `float32`**。

### 4.3 航迹与威胁处理

**主目标航迹选择：**

1. 优先选择威胁度最高的敌方航迹；
2. 威胁度按“距离近、接近率大、航迹龄期小”排序；
3. **短时衰减记忆（防瞬时失忆）**：当大过载机动导致短暂丢锁（`track_age <= 10 s`）时，置 `track_has = 0` 并持续递增 `track_age_norm`（索引 23），同时**保留末次有效航迹特征（索引 15–22）**；仅当从未探测过或 `track_age > 10 s` 时将索引 15–23 全部置零。

> **实现说明（2026-11-30，spec v3，`RlBridgePlugin.cpp::BuildObservation`）**
>
> - 记忆保存最后位置/高度/ENU 速度，以及两个时间：`SeenTime`（最后一次在航迹列表看到目标的时刻）与 `DataTime`（`WsfTrack::GetUpdateTime()`）。
> - 记忆窗口用 `SeenTime`（≤10 s）；位置外推用 `DataTime`。因为引擎会把失探航迹保留到 `drop_after_inactive` 才删除，只用丢锁时长外推会让位置停在几十秒前。
> - 雷达航迹实测 `LocationValid()=false`，位置改用「斜距 + 视线方位」重建 ENU；丢锁后用外推绝对位置相对当前本机位置/航向重算 ATA/AA/接近率，不复用旧相对角。
> - 丢锁后插件会用记忆方位向传感器发 cue（场景 `mode TRACK`），让天线/波束转回目标可能方位；`|cueAz| > 90°` 时不发。发射掩码仍只认真实航迹。
> - 已实测的边界：cue 只能覆盖「±60° 天线 + ±60° 电扫」；持续 notch 把目标甩到侧后方后无法重捕获，需要策略学会「短规避后回转」。
> - 场景侧：`track_processor` 的 `drop_after_inactive 3 s` 能让陈旧航迹尽快消失、把观测交给记忆；但单独启用会让规则策略从 16/20 掉到 0/20，必须与策略重训一起评估。

**威胁槽位：**

1. 只考虑来袭导弹或明确锁定的敌方平台；
2. 按距自机距离由近到远排序；
3. 最多 2 个槽位，不足补零；
4. 槽位顺序必须在 `obs_action_spec.json` 中固定，不能依赖容器遍历顺序。

### 4.4 归一化常量

| 常量 | 值 | 用途 |
|---|---:|---|
| `BATTLEFIELD_HALF_KM` | 75 | 战场半宽 |
| `ALT_MAX_M` | 14,000 | 高度归一化 |
| `SPEED_MAX_MPS` | 420 | 速度归一化 |
| `TRACK_RANGE_MAX_KM` | 150 | 航迹距离归一化 |
| `DELTA_ALT_MAX_M` | 10,000 | 高度差归一化 |
| `CLOSURE_MAX_MPS` | 600 | 接近率归一化 |
| `TRACK_AGE_MAX_S` | 10 | 航迹龄期归一化 |
| `THREAT_RANGE_MAX_KM` | 100 | 威胁距离归一化 |
| `BOUNDARY_MAX_KM` | 75 | 边界距离归一化 |
| `BOUNDARY_SAFETY_KM` | 30 | 外飞时强制最快向心回转的安全带宽度（按真实闭环校准） |
| `MAX_COOLDOWN_S` | 5 | 导弹发射冷却上限（M0 标定） |

所有裁剪必须在 C++ 侧完成，Python 侧只做断言，不重复改变数值。

### 4.5 真值调试字段

以下字段只允许出现在 `info["debug"]` 或评估日志中，不得进入 `obs_vec`：

- 对手真实位置、速度、航向；
- 对手真实导弹数量；
- 对手真实传感器状态；
- 仿真内部平台 ID 与真值航迹对应关系。

用途：

- 失败案例分析；
- Critic 特权信息实验；
- 教师策略蒸馏；
- 评估指标计算。

---

## 5. 动作设计

### 5.1 动作空间

```text
MultiDiscrete([5, 3, 3, 2, 2])
```

总分支长度 = 5 + 3 + 3 + 2 + 2 = **15**。

| 分支 | 名称 | 取值 | 语义 |
|---|---|---|---|
| 0 | 航向增量 | 0..4 | `-45°, -15°, 0°, +15°, +45°` |
| 1 | 高度增量 | 0..2 | `-1000 m, 0 m, +1000 m` |
| 2 | 速度档位 | 0..2 | 减速、保持、加速 |
| 3 | 雷达 | 0..1 | 关闭、开启 |
| 4 | 武器 | 0..1 | 不发射、发射 1 枚 |

### 5.2 动作到引擎的映射

| 动作 | 计算 | 引擎调用 |
|---|---|---|
| 航向 | `target_heading = wrap(current_heading + delta)` | `WsfMover::TurnToHeading(sim_time, target_heading, radial_accel, direction)` |
| 高度 | `target_alt = clamp(current_alt + delta, 1000, 14000)` | `WsfMover::GoToAltitude(sim_time, target_alt, climb_rate, keep_route)` |
| 速度 | 减速 `max(180, v-40)`；保持 `v`；加速 `min(420, v+40)` | `WsfMover::GoToSpeed(sim_time, target_speed, accel, keep_route)` |
| 雷达 | 开/关主搜索或火控雷达 | `WsfSensor::TurnOn/TurnOff` 或等价接口 |
| 发射 | 对主航迹发射 1 枚中距弹 | `WsfWeapon::Fire(sim_time, target, options)` |

说明：

1. 具体 C++ 签名以 M0 探针为准；本文只固定语义。
2. 航向使用最短转向方向；由 `WsfPath::TurnDirection` 或等价参数控制。
3. 高度与速度指令必须裁剪，不允许把越界值传给 mover。
4. 发射目标必须是当前主航迹；没有航迹时该动作应被掩码。
5. **单步内部执行顺序固定为 `机动（航向/高度/速度） → 雷达（EMCON） → 武器发射`**：若同一步内指令关闭雷达（`radar=0`）且当前武器制导依赖雷达持续照射，则当步联动屏蔽或拒绝“发射”。

### 5.3 动作掩码

动作掩码总长度 15，顺序与动作分支一致：

```text
mask = [
  heading_0, heading_1, heading_2, heading_3, heading_4,
  altitude_0, altitude_1, altitude_2,
  speed_0, speed_1, speed_2,
  radar_0, radar_1,
  fire_0, fire_1
]
```

#### 5.3.1 航向掩码

- 正常情况下 5 个档位全部可用；
- 当进入距任意边界 `< 30 km` 的安全带且当前正在外飞（$\hat{\mathbf{v}}(\psi) \cdot \mathbf{u}_{\text{center}} < 0$）时，采用向心投影判据（参见《数学相关公式及理论证明》4.3 节）。理论最小转弯半径约 8.8 km，但 `WSF_AIR_MOVER` 每秒离散重下发航向的真实闭环在 15 km 安全带下仍会越界，因此以 30 km 实测口径覆盖控制过渡：
  - 记转弯后向心投影 $g(\Delta\psi) = \hat{\mathbf{v}}'(\psi + \Delta\psi) \cdot \mathbf{u}_{\text{center}}$，最大向心投影值 $g_{\max} = \max_{\Delta\psi' \in \mathcal{A}_0} g(\Delta\psi')$；
  - 仅保留满足 $g(\Delta\psi) \ge g_{\max} - 10^{-6}$ 的航向档位（垂直冲向边界导致左右并列最优时，两侧回转档位均放开），直到当前航向重新指向战场内部；这会强制采用最快回转方向，避免有限转弯率下“略有改善但仍越界”。

```text
to_center = normalize(center - own_position)
g(Δψ)     = dot(unit_velocity_after_turn(Δψ), to_center)
max_g     = max(g(Δψ') for Δψ' in A_0)
allow(Δψ) = (g(Δψ) >= g(0)) or (g(Δψ) >= max_g - 1e-6)
```

#### 5.3.2 高度掩码

- `alt >= 13,000 m` 时屏蔽 `+1000 m`；
- `alt <= 2,000 m` 时屏蔽 `-1000 m`（`[1,000 m, 2,000 m]` 与 `[13,000 m, 14,000 m]` 仍可通过从缓冲区外选 `±1000 m` 到达，仅在进入缓冲区后屏蔽继续外推动作，在 `1,000 m` 机动下限与 `500 m` `CRASHED` 硬阈值间保留安全缓冲）；
- `0 m` 始终保留。

#### 5.3.3 速度掩码

- `speed >= 420 m/s` 时屏蔽加速；
- `speed <= 180 m/s` 时屏蔽减速；
- 保持档始终保留。

#### 5.3.4 雷达掩码

- 标准模式下两个档位始终可用；
- **课程早段降噪（推荐）**：不改变 15 维动作空间结构，可在 `C0/C1` 阶段通过 `action_mask` 将 `radar_0`（关闭雷达）屏蔽，只保留 `radar_1`（常开），待进入 `L2/L3` 战术阶段再放开 EMCON 控制；
- 若雷达已损坏，可增加仅保留兜底档的特殊处理，确保掩码非空。

#### 5.3.5 发射掩码

满足任一条件即屏蔽“发射”：

1. `track_has == 0`；
2. `ammo_left <= 0`；
3. `cooldown > 0`；
4. `in_flight >= max_in_flight`；
5. 目标距离大于最大射程，或小于最小安全射程；
6. 目标偏离角超出导引头/发射包线；
7. 平台已处于终止状态。

“不发射”始终可用。

### 5.4 掩码一致性要求

1. C++ 插件计算并下发 `action_mask`，Python 不自行推断关键物理约束。
2. Python 侧必须断言 `action_mask.sum() > 0` 且每个分支至少有一个可用动作。
3. **训练期禁止静默替换（Fail Fast）**：训练采样直接从掩码分布采样，理论上 `mask_violation` 必须恒为 `0`；若训练期出现非法动作，应记录 `mask_violation` 并**立即断言报错暴露代码 Bug**，不得静默替换后写回 buffer 破坏 on-policy 梯度无偏性。替换为该分支第一个可用动作的兜底逻辑**仅允许用于生产推理容错**。
4. 推理侧（ONNX/Java/C++）必须使用同一份掩码逻辑或同一份 spec。

---

## 6. 奖励设计

### 6.1 设计目标

1. 终局胜负必须主导奖励；
2. shaping 只用于加速学习，不得改变最优策略；
3. 防止“刷跟踪分不交战”“无脑倾泻导弹”“消极绕飞拖时间”；
4. 所有分量可解释、可记录、可消融。

### 6.2 奖励公式

建议使用 **势函数奖励塑形**：

```text
r_t = r_terminal
    + γ * Φ(s_{t+1}) - Φ(s_t)
    - c_ammo * fired_t
    - c_step
```

其中：

- `r_terminal` 发放于真实终止胜负/违规事件（`TIME_UP` 为时间窗结束的显式边界罚分 `-15`）；
- **PBRS 边界规则（对齐数学文档推论 3.1）**：`terminated=True`（不自举）时强置 $\Phi(s_{\text{next}}) = 0$；正常时间截断 `truncated=True`（保留 Critic 自举）时保持 $\Phi(s_{\text{next}}) = \Phi(s_{t+1})$；崩溃/IPC 异常截断不参与梯度更新；
- `Φ(s)` 为收缩后的有界势函数，`|Φ(s)| <= 5.0`（降低稳态折扣流血效应，单步最大隐性损耗 $\le 0.05$）；
- `γ = 0.99`；
- `c_ammo = 0.5`；
- `c_step = 0.005`。

势函数：

```text
Φ(s) = 2.5 * track_quality
     + 1.5 * angle_advantage
     + 1.0 * energy_advantage
```

各分量定义（引入雷达有效照射锥平顶函数 `g_cone`，避免惩罚 Crank / Notch 规避机动；其中 `ATA` 统一取观测索引 16–17 的水平有符号角 `ATA_signed`，不使用 3D ATA；用连续置信度 `track_confidence` 消除 10s 短时丢锁引起的势函数悬崖跳变，而武器发射掩码仍严格要求硬条件 `has_track == 1`）：

```text
track_confidence =
    1.0                                      if has_track == 1
    clip(1.0 - track_age / 10.0, 0.0, 1.0)   if ever_tracked and track_age <= 10.0
    0.0                                      otherwise

g_cone(ATA_signed) =
    1.0                                                              if |ATA_signed| <= θ_cone (50°)
    max(0, 1 - (|ATA_signed| - θ_cone) / (π - θ_cone))               if |ATA_signed| > θ_cone

track_quality =
    track_confidence * (1 - min(range / range_max, 1)) * (0.5 + 0.5 * g_cone(ATA_signed))

angle_advantage =
    track_confidence * g_cone(ATA_signed)

energy_advantage =
    clamp((normalized_alt + normalized_speed) / 2 - 0.5, -0.5, 0.5)
```

### 6.3 终局奖励

| 事件 | 奖励 | 说明 |
|---|---:|---|
| `ENEMY_KILLED` | +100 | 击毁敌方 |
| `OWN_KILLED` | -100 | 自机被击毁 |
| `CRASHED` | -100 | 撞地/低于安全高度（如 `< 500 m`） |
| `OUT_OF_BOUNDS` | -100 | 飞出战场 |
| 双方同归于尽 | -50 | 按配置可调 |
| `TIME_UP` | -15 | 时间窗结束边界罚分，抑制消极兜圈，可配置 |
| IPC 超时/引擎异常 | N/A | 标记 `truncated`，仅记诊断，不进入训练梯度 |

### 6.4 分量约束

1. 单局 shaping 累计绝对值必须小于 20，避免压过终局 ±100。
2. `track_quality` 与 `angle_advantage` 仅在存在有效航迹或 10s 短时衰减置信度窗口内非零，从未探测或超过 10s 即归零，防止无航迹刷分。
3. `angle_advantage` 使用 `ATA` 的绝对值，避免符号歧义。
4. `energy_advantage` 以战场中位能量为基准，幅度受限。
5. 弹药成本按实际发射计数，不按“尝试发射”计数。
6. 时间惩罚只用于抑制消极绕飞，不应导致智能体过早送死。

### 6.5 `info["reward_components"]`

每次 `step()` 必须记录：

```json
{
  "terminal": 0.0,
  "potential_shaping": 0.12,
  "ammo_cost": -0.5,
  "step_cost": -0.005,
  "total": -0.385,
  "phi": 0.72,
  "phi_next": 0.84,
  "fired": 1
}
```

用途：

- 训练曲线分解；
- 奖励消融；
- 失败案例分析；
- 发现 reward hacking。

### 6.6 奖励消融实验

M2 至少比较以下配置：

| 配置 | 说明 |
|---|---|
| A | 仅终局奖励 |
| B | 终局 + 跟踪 shaping |
| C | 终局 + 跟踪 + 角度 |
| D | 终局 + 跟踪 + 角度 + 能量 |
| E | D + 弹药/时间成本 |

验收时报告各配置的样本效率、胜率、平均交战时长与硬违规率。

---

## 7. 终止与截断

| 条件 | 标志 | 说明 |
|---|---|---|
| `ENEMY_KILLED` | `terminated=True` | 蓝方胜利 |
| `OWN_KILLED` | `terminated=True` | 蓝方失败 |
| `CRASHED` | `terminated=True` | 飞行安全违规 |
| `OUT_OF_BOUNDS` | `terminated=True` | 战场边界违规 |
| 双方同归于尽 | `terminated=True` | 平局/特殊结算 |
| 达到 `max_steps` | `truncated=True` | 未分胜负 |
| `mission.exe` 正常 `end_time` | `truncated=True` | 时间窗结束 |
| IPC 超时 | `truncated=True` | `info["error"]` 记录 |
| 引擎异常退出 | `truncated=True` | 回收进程与端口 |
| 插件协议错误 | `truncated=True` | 标记无效 episode |

### 7.1 终止时的清理

1. 发送 `TERMINATE` 或关闭 socket；
2. 等待 `mission.exe` 退出，超时后强制终止进程树；
3. 回收端口；
4. 保留 `run_dir` 与诊断日志；
5. 若为训练态，不保留大体积 `.evt`/`.aer`；
6. 将终止原因写入 `info["done_reason"]`。

---

## 8. 训练算法设计

### 8.1 算法选择

首期使用 `sb3-contrib` 的 `MaskablePPO`：

| 超参数 | 建议值 |
|---|---|
| `policy` | `MaskableActorCriticPolicy` |
| `net_arch` | `[256, 256]` |
| 激活函数 | `Tanh` |
| `learning_rate` | `3e-4`，线性衰减 |
| `n_steps` | `2048` per env |
| `batch_size` | `256` |
| `n_epochs` | `10` |
| `gamma` | `0.99` |
| `gae_lambda` | `0.95` |
| `clip_range` | `0.2` |
| `ent_coef` | `0.01` |
| `vf_coef` | `0.5` |
| `max_grad_norm` | `0.5` |
| `target_kl` | `0.03` |

说明：

- 观测已归一化，默认不再使用 `VecNormalize` 的 obs 归一化；
- 奖励固定缩放 `0.01`，避免终局 ±100 造成 value loss 震荡；
- 若训练不稳定，可启用 `VecNormalize(norm_reward=True)`，但必须固定统计量并随模型保存；
- 不在首期使用 LSTM；1v1 的观测已包含航迹龄期与威胁时序，MLP 足够建立基线。

### 8.2 并行采样

```text
SubprocVecEnv(
  [make_env(rank=i, seed=base_seed+i) for i in range(N)],
  start_method="spawn"
)
```

约束：

- Windows 使用 `spawn`，不要使用 `fork`；
- 每个 worker 独占一个端口与一个 `run_dir`；
- worker 数与 CPU 核数、AFSIM 单局开销匹配，首期建议 4–8；
- 每个 worker 的 `mission.exe` 必须有独立进程树监控；
- 训练态关闭遥测与冗余事件文件，但保留插件内存事件队列。

### 8.3 课程学习

| 阶段 | 对手 | 目标点估计参考 | Wilson 95% 下界门槛（n=100） |
|---|---|---|---|
| C0 | L0 靶机 | 胜率 ≥ 0.95 | 下界 ≥ **0.88**，且硬违规 = 0 |
| C1 | L1 追踪机 | 胜率 ≥ 0.85 | 下界 ≥ **0.75**，且硬违规 = 0 |
| C2 | L2 规则战术机 | 胜率 ≥ 0.70 | 下界 ≥ **0.60**，且硬违规 = 0 |
| C3（M4） | L3 策略池/自博弈 | 对历史池 ≥ 0.60 | 下界 ≥ **0.50**（100 局需胜 ≥ 60 局），且硬违规 = 0 |

晋升判定严格以 **Wilson 95% 置信区间下界**为准，避免小样本点估计偶然晋升（`0.88 / 0.75 / 0.60 / 0.50` 为工程设定下界门槛；供对照：`n=100` 且点估计 `0.95 / 0.85 / 0.70 / 0.60` 对应的精确 Wilson 95% 下界为 `0.888 / 0.767 / 0.604 / 0.502`）。

### 8.4 对手池

- **M2 基线必选 L0–L2**；冻结检查点池（L3）在 M2 作为可选探索，在 **M4 正式启用**（并补充 Elo 评分追踪）：
  - 每 50k 训练步保存一个检查点，池容量上限 20；
  - 采样策略：50% 最新检查点，50% 从历史池均匀采样；
  - 每个检查点记录训练步数、胜率、Elo 与硬违规率，写入 `metadata.json`。

### 8.5 训练预算

以下为 **步数预算**，不是时间估算：

| 课程 | 建议最小环境步数 |
|---|---:|
| C0 | 200k |
| C1 | 500k |
| C2 | 1M |
| C3 | 2M |

若课程门未通过，不进入下一阶段；优先检查奖励、掩码和场景，而不是盲目增加步数。

---

## 9. 评估设计

### 9.1 数据划分

| 集合 | 种子范围 | 用途 |
|---|---|---|
| 训练 | 0–999 | 采样与训练 |
| 验证 | 1000–1999 | 课程晋升 |
| 测试 | 10000–10099 | 最终评估，不参与调参 |
| 回归 | 固定列表 | 每日/每次提交回归 |

训练、验证、测试种子不得重叠。

### 9.2 评估指标

| 指标 | 定义 |
|---|---|
| 胜率 | `ENEMY_KILLED` / 总局数 |
| 败率 | `OWN_KILLED` / 总局数 |
| 平局率 | 时间耗尽或同归于尽 / 总局数 |
| 击杀比 | 击杀数 / 被击杀数 |
| 平均交战时长 | 从 reset 到终止的仿真秒数 |
| 平均用弹数 | 每局发射导弹数 |
| 命中率 | `WEAPON_HIT` / `WEAPON_FIRED` |
| 硬违规率 | 越界/坠毁/无效发射 / 总步数或总局数 |
| 掩码违规率 | 策略选择被掩码动作的比例 |
| 平均奖励 | 总奖励与各分量均值 |
| 动作分布 | 各分支动作频率 |
| 进程异常率 | 超时/崩溃/僵尸进程比例 |

### 9.3 统计口径

- 胜率：Wilson 95% 置信区间；
- 连续指标： bootstrap 95% 置信区间；
- 至少 100 局/对手；
- 报告均值、标准差、置信区间与样本数；
- 不报告单次最好成绩作为结论。

### 9.4 基线

至少包含：

1. 随机合法策略（只从 mask 允许的动作中采样）；
2. L0/L1/L2 规则对手；
3. 简单能量优势启发式；
4. 训练后的 MaskablePPO。

### 9.5 评估输出

```text
workspace/eval/<experiment_id>/
├── config.json
├── episodes.csv
├── summary.json
├── summary.md
├── action_distribution.png
├── reward_components.png
└── failures/
```

---

## 10. 可复现性设计

### 10.1 种子层级

```text
experiment_seed
  ├─ scenario_seed = hash(experiment_seed, episode_idx)
  ├─ afsim_random_seed = scenario_seed
  ├─ python_random_seed = scenario_seed
  ├─ numpy_seed = scenario_seed
  └─ torch_seed = scenario_seed
```

要求：

- 场景采样只使用 `scenario_seed`；
- AFSIM 场景文件写入 `random_seed <seed>` 与 `multi_threading false`；
- 训练框架的随机种子单独记录；
- 端口分配不影响物理结果，但必须记录。

### 10.2 重放协议

固定以下内容后，轨迹必须可重放：

- `spec_version`；
- 场景模板版本；
- AFSIM 版本；
- 插件版本；
- 种子；
- 动作序列；
- `Δt`；
- 平台/武器参数版本。

重放比较：

1. 事件序列（类型、时间、主体、目标）完全一致；
2. 每步观测量化哈希一致；
3. 奖励逐分量误差小于 `1e-6`；
4. 终止原因一致。

**注意：** “浮点逐位一致”应作为 M0 验证目标，而不是先验假设。若实测无法逐位一致，应使用量化哈希与容差，并在报告中明确。

### 10.3 环境指纹

每次实验写入：

```json
{
  "afsim_version": "2.9.0",
  "plugin_version": "0.1.0",
  "spec_version": "1.0.0",
  "scenario_template": "air_to_air_1v1@1.0.0",
  "python_version": "3.12.7",
  "torch_version": "...",
  "cuda": false,
  "delta_t": 1.0,
  "max_steps": 300
}
```

---

## 11. 通信协议设计

### 11.1 传输与成帧

- 传输：本地 TCP `127.0.0.1:<port>`；
- 传输抽象：`cpp_plugin/` 预留 `ITransport` 抽象接口——M0/M1 默认本地 TCP（开启 `TCP_NODELAY`，兼顾调试与跨语言通用性）；若 M0 实测单步 TCP RTT $> 2\text{ ms}$ 成为吞吐瓶颈，M2 可切换为 Windows 命名共享内存（`CreateFileMapping` + Event）后端，帧语义不变；
- 成帧：`[4 字节 uint32 大端长度][UTF-8 JSON]`；
- 每个 episode 一条连接；
- `TCP_NODELAY` 开启；
- 单帧最大长度建议 1 MiB，超出即协议错误。

### 11.2 消息类型

| 消息 | 方向 | 关键字段 |
|---|---|---|
| `HELLO` | Plugin → Python | `protocol_version`, `spec_version`, `afsim_version`, `seed`, `platforms` |
| `HELLO_ACK` | Python → Plugin | `ok`, `reason` |
| `OBS` | Plugin → Python | `step_idx`, `sim_time`, `done`, `done_reason`, `obs_vec`, `action_mask`, `events` |
| `ACT` | Python → Plugin | `step_idx`, `cmd`, `action` |
| `ERR` | 双向 | `code`, `message`, `detail` |

### 11.3 状态机

```text
CONNECTING
  → HANDSHAKE
  → RUNNING
  → TERMINATING
  → CLOSED
```

异常分支：

- 握手超时 30 s → `ERR` + 关闭；
- 单步等待超时 10 s → Python 终止进程，标记 `truncated`；
- 版本不匹配 → 拒绝启动；
- `step_idx` 重复/倒退 → `ERR` + 终止；
- socket 断开 → 清理进程与端口。

### 11.4 示例 OBS

```json
{
  "type": "OBS",
  "step_idx": 17,
  "sim_time": 17.0,
  "done": false,
  "done_reason": null,
  "obs_vec": [0.0, 0.1, 0.42, 0.65, 0.0, 1.0],
  "action_mask": [true, true, true, true, true,
                  true, true, true,
                  true, true, true,
                  true, true,
                  true, false],
  "events": [
    {"type": "TARGET_DETECTED", "time": 16.2, "actor": "blue_1", "target": "red_1"}
  ]
}
```

`obs_vec` 实际长度必须为 36；上例仅示意。

### 11.5 示例 ACT

```json
{
  "type": "ACT",
  "step_idx": 17,
  "cmd": "STEP",
  "action": [3, 1, 2, 1, 0]
}
```

`action` 长度必须为 5，且每个分量在对应分支范围内。

---

## 12. C++ 插件设计要点

### 12.1 扩展点

1. `WsfPluginVersion`：声明 ABI 版本与编译器字符串。
2. `WsfPluginSetup`：注册 `rl_bridge` 扩展。
3. Scenario Extension：解析 `rl_bridge ... end_rl_bridge` 配置块。
4. Simulation Extension：绑定 observer、投递 `RlStepEvent`、管理 socket 与状态机。

### 12.2 周期事件

`RlStepEvent::Execute()` 的职责：

1. 采集受控平台状态、航迹、威胁；
2. 清空并打包本步原子事件；
3. 计算 action mask；
4. 若未终止，发送 `OBS` 并等待 `ACT`；若已触发终止，发送终局 `OBS(done=true, done_reason=...)`（若受控平台已被删除则使用最近缓存状态做空指针保护，且不再等待 `ACT`）；
5. 应用动作（或终止时调用 `GetSimulation().Terminate()`）；
6. 继续推进时调用 `SetTime(GetTime() + mDeltaT)` 并返回 `WsfEvent::cRESCHEDULE`；终止时返回 `WsfEvent::cDELETE`。

要求：

- 不在回调中做阻塞磁盘 I/O；
- 不在回调中创建大量临时对象；
- 所有异常必须转为 `ERR`，不能抛到引擎；
- 等待必须有超时，不能无限阻塞；
- 终止时必须确保已发出终局 `OBS(done=true)` 帧并清理状态后再调用 `Terminate()`。

> **时钟模式说明**：训练态（`-es`）直接在 `RlStepEvent::Execute()` 内通过 `ITransport` 同步阻塞收发，不引入外部时钟源竞态；M3 `-rt` 交互式 Cesium 推演若需前端人工暂停、单步推进或调整倍速，可按需接入 AFSIM 2.9 原生 `WsfSimulation::SetTimeParameters` / `Pause` / `Resume` / `PauseAndRequestAdvance`（已核实位于 `WsfSimulation.cpp:953-1018`）。

### 12.3 观测采集

需要从 C++ 侧获取：

- 平台位置、姿态、速度、燃油、存活状态；
- 传感器开关与状态；
- 武器库存、冷却、在飞导弹；
- 主航迹的距离、方位、ATA、AA、高度差、接近率、龄期；
- 来袭威胁列表；
- 战场边界距离。

具体 API 以 M0 探针为准。若某字段无法直接获取，应在 `obs_action_spec.json` 中标记 `source: approximated`，不得静默填零。

### 12.4 动作应用

| 动作 | C++ 接口 | 失败处理 |
|---|---|---|
| 航向 | `WsfMover::TurnToHeading` | 记录 `ACTION_REJECTED`，保持原航向 |
| 高度 | `WsfMover::GoToAltitude` | 裁剪后重试一次，仍失败则记录 |
| 速度 | `WsfMover::GoToSpeed` | 裁剪后重试一次，仍失败则记录 |
| 雷达 | `WsfSensor::TurnOn/TurnOff` | 记录传感器不可用 |
| 发射 | `WsfWeapon::Fire` | 返回失败码，记录 `FIRE_REJECTED` |

所有拒绝都必须进入 `events`，供 Python 侧统计和调试。

### 12.5 线程模型

- 仿真回调运行在仿真线程；
- socket 收发在仿真线程内同步完成；
- 遥测（如启用）使用独立非阻塞队列与工作线程；
- 训练态关闭遥测，避免线程竞争；
- 不在 observer 回调中直接写 socket，先进入队列，由 step 事件统一发送。

---

## 13. 环境与运行管理

### 13.1 `AfsimAirCombatEnv`

建议接口：

```python
class AfsimAirCombatEnv(gymnasium.Env):
    def reset(self, *, seed=None, options=None):
        ...
        return obs, info

    def step(self, action):
        ...
        return obs, reward, terminated, truncated, info

    def close(self):
        ...
```

`info` 至少包含：

```text
run_id, episode_seed, step_idx, sim_time,
done_reason, events, reward_components,
action_mask, mask_violation, error
```

### 13.2 `RunManager`

职责：

1. 分配唯一 `run_id` 与目录；
2. 从端口池分配空闲端口；
3. 生成场景文件；
4. 启动 `mission.exe`，设置 `WSF_PLUGIN_PATH` 与端口环境变量；
5. 捕获 stdout/stderr；
6. 监控进程树；
7. 超时/异常时强制终止；
8. 回收端口；
9. 写 `run_manifest.json`。

### 13.3 目录结构

```text
workspace/runs/<experiment_id>/<episode_id>/
├── scenario.json
├── main.txt
├── run_manifest.json
├── plugin.log
├── mission.stdout.log
├── mission.stderr.log
├── events.jsonl
├── obs.parquet
├── reward.jsonl
└── result.json
```

**训练态无盘化原则**：训练期（3M+ 步、数万局）默认全内存运行，**不在每局结束落盘** `obs.parquet`、`events.jsonl`、`reward.jsonl` 或 `.evt`/`.aer`，避免产生海量小文件拖垮 NTFS；仅对失败/超时异常局、抽样诊断局以及 M2/M4 评估局写完整产物目录。

---

## 14. 场景模板设计

### 14.1 纯净化原则

1. 蓝方受控平台不挂载任何自动交战、自动规避、行为树或默认射手；
2. 红方按课程等级挂载规则脚本或冻结策略；
3. 场景中不包含 `CUI//REL TO USA ONLY` 的官方 demo 脚本；
4. 所有随机性由 `seed` 控制；
5. 所有平台/武器参数写入模板版本号。

### 14.2 模板参数

| 参数 | 范围/默认 | 说明 |
|---|---|---|
| `blue_count` | 1 | 首期固定 |
| `red_count` | 1 | 首期固定 |
| `initial_range_km` | 45–95 | 均匀采样 |
| `initial_alt_m` | 4000–10000 | 双方独立采样 |
| `initial_speed_mps` | 220–320 | 双方独立采样 |
| `initial_bearing_deg` | 0–360 | 相对方位 |
| `heading_offset_deg` | -30–30 | 初始航向扰动 |
| `duration_sec` | 300 | 单局窗口 |
| `delta_t` | 1.0 | 决策周期 |
| `random_seed` | 由 seed 派生 | AFSIM 随机种子 |
| `opponent_level` | L0–L3 | 课程对手 |

### 14.3 课程对手

| 等级 | 实现方式 | 说明 |
|---|---|---|
| L0 | 固定航向/高度/速度 | 不开火、不规避 |
| L1 | 规则脚本：雷达开机、追踪、迎头 | 不发射或简单发射 |
| L2 | 规则脚本：发射、置尾、Crank/Notch | 需要事件触发 |
| L3 | 冻结检查点策略 | 通过同一协议驱动红方 |

M2 只要求 L0–L2；L3 在 M4 启用。

---

## 15. ONNX 与跨端推理

### 15.1 模型包

```text
model_bundle/
├── model.onnx
├── obs_action_spec.json   # 含全部归一化常量（单一事实源）
└── metadata.json
```

`metadata.json` 至少包含：

- AFSIM 版本；
- 插件版本；
- `spec_version`；
- 场景模板版本；
- `delta_t`；
- 训练种子；
- 训练步数；
- 评估指标；
- 对手池版本。

### 15.2 ONNX 输入输出

```text
inputs:
  obs: float32[1, 36]
  action_mask: bool[1, 15]

outputs:
  action_logits: float32[1, 15]
  action: int64[1, 5]
```

说明：

- `action_logits` 为拼接后的 15 维；按分支偏移 `[0, 5, 8, 11, 13]` 切分；
- **推荐导出封装**：使用 `ExportablePolicyWrapper(nn.Module)` 将分支切分、`-1e8` 掩码叠加与逐分支 `argmax` 直接固化进 `model.onnx` 计算图内，避免 Java/C++ 推理端重复手写掩码逻辑；
- 若单独使用 `action_logits`，推理侧必须按同一 `obs_action_spec.json` 先掩码再取 `argmax`。

### 15.3 一致性门禁与 Margin 审计

- **同输入导出校验（$\epsilon_{\text{obs}} = 0$）**：同一 `obs` 与 `action_mask` 输入下，PyTorch 与 ONNX logits 最大绝对误差 `< 1e-5`（即 $\epsilon_{\text{ort}} < 10^{-5}$）；若在 `margin > 2e-5` 的步上发生动作翻转，**直接阻断发布**；若仅在 `margin < 2e-5` 极小平局边界发生翻转，记录告警供排查；
- **跨语言端到端校验（$\epsilon_{\text{obs}} > 0$）**：当特征由 Java/C++ 独立计算时，记录实测特征最大误差 $\epsilon_{\text{obs}}$、推理误差 $\epsilon_{\text{ort}}$ 与逐动作最小 margin，按误差充分界 $2(L_\theta \epsilon_{\text{obs}} + \epsilon_{\text{ort}})$ 审计（动作翻转且 $\Delta_k > 2(L_\theta \epsilon_{\text{obs}} + \epsilon_{\text{ort}})$ 时阻断发布）；
- 至少覆盖 3 个不同场景种子，连续 100 步重点检查；
- 存在真实不一致时阻塞发布。

---

## 16. 测试设计

### 16.1 测试分层

| 层级 | 内容 | 依赖引擎 |
|---|---|---|
| L0 单元 | 归一化、掩码、奖励、协议编解码 | 否 |
| L1 契约/环回 | Mock 插件 ↔ Python 状态机、超时、断连 | 否 |
| L2 引擎集成 | 插件加载、动作生效、确定性、1000 step | 是 |
| L3 训练一致性 | PyTorch vs ONNX、跨端推理 | 否/是 |
| L4 评估回归 | 多种子胜率、课程门、Cesium 对照 | 是 |

### 16.2 必测用例

1. `obs_vec` 长度、范围、无 `NaN`；
2. 无航迹时索引 15–23 为零；
3. 威胁槽位排序稳定；
4. 每个分支至少一个动作可用；
5. 发射掩码 7 个条件逐条覆盖；
6. 势函数塑形在终止步正确结算；
7. 同种子同动作序列重放一致；
8. 端口冲突时自动换端口；
9. 插件崩溃时进程树被回收；
10. 超时后 `truncated=True` 且 `info["error"]` 有诊断；
11. ONNX 与 PyTorch 动作一致；
12. 随机合法策略不产生 mask violation。

### 16.3 回归集

固定 20–50 个场景种子，覆盖：

- 远距迎头；
- 近距交叉；
- 低空；
- 高空；
- 边界附近；
- 无航迹；
- 单威胁/双威胁；
- 弹药耗尽；
- 雷达关闭；
- 时间耗尽。

每次修改奖励、掩码、观测或插件后必须跑回归。

---

## 17. 关键风险与缓解

| 风险 | 影响 | 缓解 |
|---|---|---|
| 插件 ABI 不匹配 | DLL 无法加载 | M0 先验证 VS2019/v142 与 `WSF_PLUGIN_API_COMPILER_STRING` |
| 同步 socket 阻塞 | 仿真挂死 | 单步超时、握手超时、进程树强杀 |
| 观测泄漏真值 | 策略不可部署 | 策略输入只取传感器航迹；真值只进 `info.debug` |
| 掩码与引擎不一致 | 非法动作或死锁 | C++ 计算 mask，Python 断言，回归覆盖 |
| 奖励 hacking | 不交战也能高分 | 势函数塑形、弹药成本、时间惩罚、消融实验 |
| 稀疏奖励 | 学习慢 | 课程学习、势函数、L0 起步 |
| 课程跳跃 | 策略崩溃 | Wilson 下界晋升、固定评估种子 |
| 事件残留 | 读到上一局 | 唯一 `run_dir`、进程隔离、清理旧文件 |
| 并行端口冲突 | 采样失败 | 端口池、每 worker 独立端口、启动前探测 |
| 训练吞吐低 | 实验周期长 | `-es`、关闭遥测/`.evt`、4–8 并发、预留 `ITransport` 切换 Windows 共享内存（`CreateFileMapping`）与后续 MsgPack |
| 物理参数漂移 | 模型失效 | spec/模板/引擎版本三元组绑定，变更即升版 |
| 合规风险 | 无法交付 | 受控环境、禁止公共仓/云、输出脱敏 |

---

## 18. 设计落地映射

| 设计模块 | 对应阶段 | 交付物 |
|---|---|---|
| 插件 ABI、控制 API、确定性 | M0 | `cpp_plugin/` 最小骨架、`Doc/M0-探针报告.md` |
| 36 维观测、动作、掩码、协议 | M1 | `protocol/obs_action_spec.json`、`AfsimAirCombatEnv` |
| 奖励、课程、并行采样 | M2 | `afsim_rl/rewards/`、`afsim_rl/train/` |
| ONNX、跨端一致性 | M2 | `model_bundle/`、一致性报告 |
| 遥测、CZML、Cesium | M3 | `afsim_rl/telemetry/`、演示页面 |
| 多智能体、自博弈、上游适配 | M4 | PettingZoo 环境、`afsim_lg_adapter.py` |

---

## 19. 待 M0 校准的问题

以下问题必须在 M0 探针中给出明确结论，不能带入 M1：

1. `WsfAirMover` 的航向/高度/速度接口签名与返回值；
2. `WsfSensor` 开关与航迹查询的准确 API；
3. `WsfWeapon::Fire` 的 `FireTarget` / `FireOptions` 构造方式；
4. `WsfObserver` 事件回调的线程与生命周期；
5. `RlStepEvent` 在 `t=0` 的首次触发时机；
6. 同步 socket 阻塞是否影响仿真调度或其他插件；
7. `random_seed` + `multi_threading false` 的实际确定性边界；
8. 单步开销、单步本地 TCP RTT 延迟分布（`P50 / P95 / P99`，用于评估 M2 是否切换共享内存）、单局启动开销与并发上限；
9. 纯模板场景中默认射手是否完全不存在；
10. 插件加载失败时的诊断输出与退出码。

---

## 20. 设计验收摘要

### M1 设计验收

- [ ] 36 维观测字段、顺序、范围与 spec 一致；
- [ ] 动作 15 维掩码每个分支至少一个可用；
- [ ] `check_env` 通过；
- [ ] 1000 step 无死锁、无僵尸进程；
- [ ] 同种子同动作重放一致；
- [ ] 超时/断连可恢复。

### M2 设计验收

- [ ] MaskablePPO 在 L0–L2 课程上完成训练；
- [ ] 学习策略显著优于随机合法策略；
- [ ] 硬违规率为 0；
- [ ] 奖励消融报告完成；
- [ ] ONNX 与 PyTorch 动作一致；
- [ ] 多种子评估报告完成。

### M3/M4 设计验收

- [ ] `-rt` 推演与训练态物理一致；
- [ ] CZML 与 `.aer` 时间戳/位置对齐；
- [ ] 2v2 观测/动作槽位可扩展；
- [ ] 上游 AfsimLangGraph 适配器不污染核心链路。

---

## 21. 结论

本设计的核心是 **把学习问题限制在可控、可复现、可归因的 1v1 空战闭环内**：

- 观测只取传感器可观测信息，保证策略可部署；
- 动作使用离散宏指令与硬掩码，保证可解释与可验证；
- 奖励以终局胜负为主、势函数塑形为辅，避免 reward hacking；
- 训练使用 MaskablePPO 与课程学习，先建立稳定基线；
- 通过 `obs_action_spec.json` 与 ONNX 保证跨语言一致性；
- 通过 M0 探针校准 C++ API、确定性与性能，再进入 M1。

本文的所有默认值均为 **设计基线**，不是最终物理参数。M0/M1 的实测结果应回写到本文与 `obs_action_spec.json`，并以版本化方式管理变更。

---

**文档结束**
