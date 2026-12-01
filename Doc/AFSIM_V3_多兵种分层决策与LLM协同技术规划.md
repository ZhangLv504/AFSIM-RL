# AFSIMRL V3 技术规划文档：多兵种分层决策与 LLM 协同架构

| 项目 | 内容 |
|---|---|
| 文档版本 | v3.0（架构演进规划） |
| 编制日期 | 2026-12-01 |
| 适用仓库 | `D:/AiProjs/TwoProjs/CustomProjs/AFSIMRL/` |
| 上游基线 | `Doc/AFSIM强化学习环境建设规划.md`（v2.0）、`Doc/AFSIM强化学习设计文档.md`（v1.0）、`Doc/L2可学性修复交接记录.md` |
| 核心命题 | **AfsimLangChain 离线脚本编排 + AFSIM 原生 OODA 物理/技能执行 + RL 高层战术指挥决策** |
| 目标读者 | 接手开发的其他大模型（LLM）、RL 算法工程师、C++ 插件开发者、场景/Agent 工程人员 |

---

## 1. 给接手大模型与研发的 1 分钟速览（TL;DR）

如果你是第一次接手本项目，请先建立以下三个核心认知：

1. **我们要做什么**：构建一个面向**空地多兵种协同作战（战斗机 + 坦克/装甲单元 + 防空导弹/雷达等）**的智能化仿真与决策系统。架构上采用三层解耦：
   - **战前/离线编排层（`AfsimLangChain` + 静态契约校验器）**：用大模型将自然语言作战意图生成合规的 AFSIM 想定脚本、兵力编成与兵种技能绑定。
   - **仿真与底层 OODA 执行层（`AFSIM 2.9` + `wsf_rl_bridge` C++ 插件）**：保留 AFSIM 原生雷达/ESM/地面通视探测（Observe）、航迹融合（Orient）与各兵种成熟战术技能执行（Act + 底层微操）。
   - **上层战术决策层（RL 智能体，导出为跨端 `ONNX`）**：**不再用 RL 学 1Hz 的转弯/加减速微操**，而是让 RL 站在**联合战术指挥官**视角，按事件驱动或宏步长（5~10 秒），为多个异构单元决策**“用什么战术技能 + 打哪个目标 / 去哪个区域”**。
2. **我们现在已经有什么（V2 基线资产）**：
   - 已打通 `AFSIM 2.9 (mission.exe)` ↔ C++ 插件 `wsf_rl_bridge.dll` ↔ Python `Gymnasium` ↔ `SubprocVecEnv` + `MaskablePPO` ↔ `ONNX` 导出与数值一致性校验的完整工程闭环。
   - 已形成严格版本化的协议规范（`protocol/obs_action_spec.json` v4、`protocol/wire_protocol.md` v1）与干净的 1v1 模板（`scenarios/air_to_air_1v1/duel_1v1.txt`）。
3. **为什么必须从 V2 升维到 V3**：
   - 在 V2 1v1 L2 课程中，经历大量工程修补（30km 边界盾、雷达重捕获、10秒记忆外推、PBRS 势能与压迫奖励），PPO 达到 **79 胜 / 0 负 / 21 超时（79%）**，依然落后于确定性规则 Notch 基线的 **86 胜 / 0 负 / 14 超时（86%）**（详见 `Doc/L2可学性修复交接记录.md`）。
   - 结论非常明确：**把 RL 放在单机 1Hz 飞控微操层性价比极低，且 36 维定长向量无法容纳“飞机 + 坦克 + 防空”等变长异构实体。** V3 必须把“飞控/规避/寻路”还给 AFSIM 原生规则技能库，把 RL 抬升到**跨兵种战术指挥与目标分配层**。

### 1.1 仓库现有资产盘点与复用策略

| 目录 / 文件 | 当前用途与状态 | V3 演进策略 |
|---|---|---|
| `afsim2.9en/` | AFSIM 2.9.0 引擎本体（只读，不可改源码或二进制） | **原样复用**，继续通过 `WSF_PLUGIN_PATH` 挂载自研插件 |
| `cpp_plugin/` & `wsf_rl_bridge.dll` | V2 C++ 仿真扩展插件，实现 TCP 帧通信、36 维观测与 15 维动作掩码 | **保留 V2 兼容**，新增 `protocol_version = 2` 异构实体协议与技能分发器 |
| `protocol/obs_action_spec.json`（v4） | V2 1v1 单一事实源（36 维 Obs + 15 维 Action/Mask） | **冻结留档**；V3 新增 `protocol/joint_ops_spec.json` |
| `protocol/wire_protocol.md` | TCP 4 字节大端长度前缀 + UTF-8 JSON 成帧规范 | **复用底层成帧机制**，扩展 `protocol_version = 2` 消息体 |
| `afsim_rl/env/`、`rewards/`、`scenario/`、`train/`、`inference/` | V2 Python 训练、评估、ONNX 导出与单元测试（含 29 项基线单测） | **保留 V2 测试绿灯**，在其旁路新增 V3 异构环境、注意力策略网络与训练管线 |
| `scenarios/air_to_air_1v1/duel_1v1.txt` | V2 1v1 自包含纯净空战模板 | **作为 V2 回归基线**；从中抽取 `RL_SEARCH_RADAR`、`RL_RWR` 与导弹模型作为 V3 空中装备模板库 |
| `Doc/L2可学性修复交接记录.md`、`Doc/M2.x-雷达指向重捕获工作记录.md`、`Doc/当前奖励设计.md` | 记录了 V2 实测数据、边界盾、丢锁记忆与奖励教训 | **V3 避坑依据**（特别是不能丢弃物理真实性与先建规则基线原则） |
| `AfsimLangGraph/`（同级外部目录） | 外部独立项目，只读借鉴源 | **禁止修改其中任何文件**；`AfsimLangChain` 作为上游编排器通过标准契约输出脚本 |

---

## 2. 为什么从 V2 升维到 V3？（架构演进动机）

### 2.1 V2 暴露的四大结构性瓶颈

1. **用昂贵的 RL 硬学廉价的解析控制律**：航向增减、防越界回转、Notch 置尾角保持、雷达丢失重捕获属于几何控制问题。几十行规则基线即可稳拿 86% 胜率，而 PPO 需数十万步试错才勉强接近 79%，一旦环境物理参数微调又需重训。
2. **36 维定长向量锁死多平台与异构扩展**：`protocol/obs_action_spec.json` 写死了 `BLUE1` 自机 14 维 + 主目标 `RED1` 10 维 + 2 威胁槽 10 维 + 全局 2 维。当场景扩展到 `2 架战斗机 + 4 辆坦克 + 1 座防空雷达` 且战中随时出现阵亡或新增侦察目标时，定长槽位架构直接失效。
3. **跨兵种底层微操不可维护**：战斗机关注空速/高度/离轴角，坦克关注地形坡度/掩体遮蔽/通视距离，防空雷达关注 EMCON 开关与扇区覆盖。若为每种装备分别训练底层微操 RL，工作量与调参复杂度呈指数级爆炸。
4. **体系对抗的真正难点不在微操，而在协同**：人类规则最难写死的是**跨兵种资源分配与时机抉择**——例如：“敌方防空雷达开机威胁极大时，坦克应暂停突击先占掩体，让战斗机携带反辐射或精确武器执行 SEAD 敲掉防空，再令坦克推进夺控，遇敌伏击时放烟幕并呼叫空中 CAS 支援”。这正是 RL 最擅长的序贯博弈空间。

### 2.2 V2 与 V3 架构核心对比

| 维度 | V2（当前 1v1 空战基线） | V3（多兵种分层决策与 LLM 协同） |
|---|---|---|
| **RL 定位** | 单机飞控/火控微操员 | **联合战术指挥官（Commander / Tactical Decide）** |
| **决策周期** | 固定 `Δt = 1.0 s`（300~600 步/局） | **事件驱动 + 宏步长 `Δt_macro = 5~10 s`**（30~60 步/局） |
| **观测表征** | 36 维固定长度 `float32` 向量 | **变长异构实体集合（Tokens）+ 16×16 空间态势栅格（Grid）** |
| **动作空间** | `MultiDiscrete([5,3,3,2,2])` 航向/高/速/雷达/发弹 | **按兵种掩码的战术技能原语 + 目标/区域指针 `(unit_id, skill_id, ptr)`** |
| **OODA 归属** | 纯净平台从第 0 秒到结束 100% 由 RL 接管底层 | **O(观测)+O(融合)+底层技能执行(Act)留给 AFSIM；宏观/协同 Decide 交给 RL** |
| **多兵种支持** | 仅 1v1 固定飞机 | **任意数量飞机 + 坦克 + 防空等异构混合编队** |
| **LLM 角色** | 未正式接入（仅规划为 M4 适配器） | **`AfsimLangChain` 战前生成想定与技能装配 + 静态契约门禁把关** |

---

## 3. 总体架构与 OODA 职责划分

### 3.1 四层解耦总体拓扑

```text
┌────────────────────────────────────────────────────────────────────────────┐
│  L1. 战前与离线编排层：AfsimLangChain + Contract Validator（静态契约门禁）   │
│  · 自然语言 → 生成 AFSIM 兵力编成、地形夺控区、红方战术、兵种标准技能挂载      │
│  · 硬性校验：禁止挂载抢控自动脚本、检查技能接口与协议 spec_version 一致性       │
│  · 离线回流：收集仿真败局/边界样本，生成变体想定扩充训练与评测池（不进实时闭环）│
└───────────────────────────────────┬────────────────────────────────────────┘
                                    │ 输出合规 AFSIM 场景目录 (main.txt + units)
                                    ▼
┌───────────────────────────────────┴────────────────────────────────────────┐
│  L2. 仿真与多兵种技能执行层：AFSIM 2.9（mission.exe -es / -rt）             │
│                                                                            │
│   [Observe 观察]           [Orient 判断]            [Act & Skill 技能执行]  │
│   · 机载雷达/RWR           · WsfTrackProcessor      · 飞机: CAP/BVR/SEAD/Notch│
│   · 坦克光电/直瞄通视       · 跨平台数据链融合       · 坦克: 掩体推进/伏击/烟幕 │
│   · 防空搜索/火控雷达       · 威胁评估/目标关联       · 防空: 静默/开机/拦截/转移│
│   · 地形高程与遮蔽判定                               · 底层飞控/寻路/安全边界盾  │
└───────────────────▲───────────────────────────────────┬────────────────────┘
                    │ 事件驱动 / 宏步长异步-同步帧         │
                    │ TCP + 长度前缀 JSON (protocol v2)  │ (wsf_rl_bridge v2)
┌───────────────────┴───────────────────────────────────▼────────────────────┐
│  L3. 战术决策与训练层（Python 训练 / 跨端 ONNX 推理）                        │
│  · 编码器：分类型实体 MLP + Self-Attention Transformer + 空间栅格 CNN        │
│  · 决策头：Per-Unit Masked Skill Head + Pointer Target/Zone Head            │
│  · 导出包：model_bundle/ (model.onnx + joint_ops_spec.json + metadata)     │
└───────────────────────────────────┬────────────────────────────────────────┘
                                    │ 异步只读态势流 (推演态开启 / 训练态关闭)
                                    ▼
┌────────────────────────────────────────────────────────────────────────────┐
│  L4. 展示与交互层：Java / Python 态势网关 → Cesium 三维前端 / AFSIM Mystic    │
└────────────────────────────────────────────────────────────────────────────┘
```

### 3.2 关键概念界定：全托管纯净平台 vs 技能托管平台

1. **全托管纯净平台（V2 模式）**：平台拆掉所有自动行为树、自动任务处理器和自动射手，只留 Mover/Sensor/Weapon 硬件，RL 从头到尾直接输出航向/高度/速度/发射指令。优点是无控制权冲突；缺点是 RL 必须自己从零学飞控和防越界。
2. **技能托管平台（V3 推荐模式）**：受控平台仍禁止挂载“会擅自决定宏观战术和开火意图”的黑盒自动大脑，但挂载**受控技能执行器（Skill Executor）**——平时处于待命或只执行上一轮指挥官下发的技能原语（如 `EVADE_NOTCH` 或 `ADVANCE_COVER`），由 AFSIM 原生 OODA 负责该技能内部的平滑轨迹跟踪、避障、雷达指向与导弹导引，**保证控制权单写者互斥（Single-Writer Mutex）**。

### 3.3 OODA 环精确分工表

| OODA 阶段 | 负责主体 | 具体职责与实现机制 |
|---|---|---|
| **Observe（观察）** | **AFSIM 原生** | 雷达、ESM/RWR、地面光电/视距传感器、防空雷达、地形遮蔽检测。RL 仅可通过选择带有 EMCON 语义的技能（如防空 `EMCON_SILENT` / `SEARCH_ACTIVE`）间接开关传感器。 |
| **Orient（判断/态势）** | **AFSIM + RL 编码器协作** | AFSIM `WsfTrackProcessor` 完成多传感器航迹融合、丢失记忆外推与友邻态势共享；`wsf_rl_bridge v2` 打包为异构实体集合与 16×16 空间栅格；RL 的 Transformer 隐藏层完成跨兵种威胁关联与全局价值评估。 |
| **Decide（决策）** | **RL 智能体（或混合行为树）** | 宏观战役与协同决策核心：决定每个存活单元下一阶段执行的**战术技能原语 `skill_id`** 及其指向的**敌方目标 `target_track_id` 或战术区域 `zone_id`**。 |
| **Act（行动）** | **AFSIM 技能执行器 + 硬安全掩码** | 技能执行器将宏指令译为 `WSF_AIR_MOVER` / `WSF_GROUND_MOVER` / `WsfWeapon` 的连续物理控制与底层安全限幅（不撞地、不出界、不向友军开火）。 |

---

## 4. V3 异构实体通信协议规范（`protocol_version = 2` 草案）

底层传输严格复用 `protocol/wire_protocol.md` 已验证机制：**本地 TCP、Plugin 作客户端、Python 作监听服务端、`[4 字节 uint32 大端长度][UTF-8 JSON]` 成帧、`TCP_NODELAY`**。为与 V2（`protocol_version: 1`）并存，V3 升级为 `protocol_version: 2`。

### 4.1 触发机制（事件驱动 + 宏步长保底）

与 V2 固定每 `1.0 s` 阻塞一次不同，V3 插件在事件队列中注册：
- **保底宏定时器**：默认 `macro_interval = 5.0 s`（或 `10.0 s`），若期间无重大事件，到点采样一次全局态势并允许 RL 调整指令；
- **关键事件即时中断触发**（带最短冷却 `min_replan_cooldown = 1.0 s` 防抖）：
  1. `NEW_CONTACT`：侦察到此前未发现的新敌方单位（如防空雷达开机、隐蔽坦克露头）；
  2. `THREAT_ALERT`：己方空中或地面单位收到 RWR 照射告警或来袭导弹告警；
  3. `SKILL_DONE` / `SKILL_FAILED`：某单位当前执行的技能完成（到达目标区、目标被摧毁、弹药打光）；
  4. `UNIT_KILLED`：己方或已发现敌方任意战斗单元被摧毁；
  5. `ZONE_CAPTURED`：夺控区控制权发生变更。

### 4.2 握手消息 `HELLO` / `HELLO_ACK`

```json
{
  "type": "HELLO",
  "protocol_version": 2,
  "spec_version": 10,
  "afsim_version": "2.9.0",
  "macro_interval": 5.0,
  "min_replan_cooldown": 1.0,
  "max_friendly": 12,
  "max_enemies": 16,
  "max_zones": 6,
  "grid_shape": [5, 16, 16],
  "skill_catalog_hash": "v1_air_tank_sam"
}
```
Python 侧校验 `protocol_version == 2` 与 `skill_catalog_hash` 一致后回复 `{"type":"HELLO_ACK","ok":true}`。

### 4.3 观测帧 `OBS`（Plugin → Python）

> **POMDP 红线**：`detected_enemies` 只能来自友方融合航迹表（`WsfTrackProcessor`），严禁泄漏未探测敌方单位的真值坐标或剩余弹药！

```json
{
  "type": "OBS",
  "step_idx": 14,
  "sim_time": 42.0,
  "trigger_reason": "UNIT_KILLED",
  "trigger_unit_id": "RED_SAM_1",
  "done": false,
  "done_reason": "",
  "friendly_units": [
    {
      "unit_id": "BLUE_F1",
      "unit_type": "AIR_FIGHTER",
      "alive": true,
      "x_norm": -0.25, "y_norm": 0.12, "alt_norm": 0.58,
      "vx_norm": 0.61, "vy_norm": 0.18,
      "hp_ratio": 1.0,
      "ammo_primary_ratio": 0.50,
      "ammo_secondary_ratio": 1.0,
      "fuel_ratio": 0.78,
      "sensor_on": 1,
      "under_threat": 0,
      "current_skill": "SEAD_STRIKE",
      "current_target_idx": 0,
      "skill_elapsed_norm": 0.35,
      "valid_skills_mask": [1, 1, 1, 1, 1, 1]
    },
    {
      "unit_id": "BLUE_TANK_1",
      "unit_type": "GROUND_TANK",
      "alive": true,
      "x_norm": -0.60, "y_norm": -0.10, "alt_norm": 0.02,
      "vx_norm": 0.04, "vy_norm": 0.00,
      "hp_ratio": 1.0,
      "ammo_primary_ratio": 1.0,
      "ammo_secondary_ratio": 1.0,
      "fuel_ratio": 0.92,
      "sensor_on": 1,
      "under_threat": 0,
      "current_skill": "HOLD_AMBUSH",
      "current_target_idx": -1,
      "skill_elapsed_norm": 0.80,
      "valid_skills_mask": [1, 1, 0, 1, 1, 0]
    }
  ],
  "detected_enemies": [
    {
      "track_id": "TRK_002",
      "est_type": "GROUND_TANK",
      "x_norm": 0.35, "y_norm": -0.05, "alt_norm": 0.02,
      "vx_norm": -0.03, "vy_norm": 0.01,
      "track_age_norm": 0.10,
      "is_emitting": 0,
      "threat_level": 0.65,
      "assigned_count": 0
    }
  ],
  "tactical_zones": [
    {
      "zone_id": "ZONE_ALPHA",
      "x_norm": 0.20, "y_norm": 0.00,
      "radius_norm": 0.10,
      "owner": 0,
      "capture_progress": 0.15
    }
  ],
  "grid_map_b64": "<5x16x16 float32 base64>",
  "events": [
    "42.0|UNIT_KILLED|RED_SAM_1",
    "42.0|SKILL_DONE|BLUE_F1|SEAD_STRIKE"
  ]
}
```

### 4.4 动作帧 `ACT`（Python → Plugin）

一次决策可同时为多个己方单位刷新指令；对于仍需保持当前技能的单位，允许下发 `KEEP`（或重申当前技能）避免打断已有连续机动：

```json
{
  "type": "ACT",
  "step_idx": 14,
  "cmd": "STEP",
  "orders": [
    {
      "unit_id": "BLUE_F1",
      "skill": "CAS_SUPPORT",
      "target_track_id": "TRK_002",
      "zone_id": ""
    },
    {
      "unit_id": "BLUE_TANK_1",
      "skill": "ADVANCE_COVER",
      "target_track_id": "",
      "zone_id": "ZONE_ALPHA"
    }
  ]
}
```

---

## 5. 多兵种战术技能原语库设计（Skill Primitives Catalog v1）

所有技能均在 AFSIM 侧实现为**“可中断的状态机 / 行为树原子节点”**。每个单元同一时刻仅激活 1 个技能，由 C++ 桥接层维护 `control_owner` 互斥状态。

### 5.1 战斗机（`AIR_FIGHTER`）

| `skill_id` | 参数类型 | AFSIM 原生执行逻辑 | 完成 / 中断条件 |
|---|---|---|---|
| `CAP_PATROL` | `zone_id` | 在指定空域按 8 字或跑道型航线巡逻，搜索雷达周期扫描 | 收到新指令 / 进入接敌事件中断 |
| `BVR_ENGAGE` | `target_track_id` | 爬升加速占据能量优势，进入包线自动发射并执行 **Crank 偏置**（直接复用 V2 验证过的规则） | 目标摧毁 / 目标丢失超时 / 来袭弹触发告警 |
| `SEAD_STRIKE` | `target_track_id` | 针对敌方辐射源（防空雷达）执行低空或防区外攻击航线并投放反辐射/对地弹药 | 目标摧毁 / 对地弹尽 |
| `CAS_SUPPORT` | `target_track_id` 或 `zone_id` | 抵近目标区压制/打击敌方地面装甲单元 | 目标摧毁 / 弹尽 / 遭遇防空锁定 |
| `EVADE_NOTCH` | 无 | **直接复用 V2 `rule_baseline.py` 86% 胜率的成熟 Notch + 下俯规避控制律** | 最近来袭威胁解除（闭合率≤0 或距离拉大） |
| `RTB_HOLD` | 无 | 脱离交战并向友方安全空域或基地返航 | 到达安全点 / 场景结束 |

### 5.2 坦克 / 装甲单元（`GROUND_TANK`）

| `skill_id` | 参数类型 | AFSIM 原生执行逻辑 | 完成 / 中断条件 |
|---|---|---|---|
| `ADVANCE_COVER` | `zone_id` | 利用地形高程与遮蔽路线（`WSF_GROUND_MOVER` / 路点图）向指定区域推进 | 到达夺控区 / 遭遇直瞄威胁 |
| `HOLD_AMBUSH` | `zone_id` | 停留在掩体位置降低特征暴露，光电/雷达监视指定方向 | 收到新指令 / 遭遇打击 |
| `FOCUS_FIRE` | `target_track_id` | 在有效通视与射程内停车/慢速精准瞄准射击指定目标（`valid_skills_mask` 需校验地形 LOS 通视） | 目标摧毁 / 失去通视 / 主炮弹尽 |
| `SMOKE_RETREAT` | `zone_id` | 触发烟幕/红外遮蔽特征下降并沿安全路径后撤至后方掩体 | 到达掩体 / 烟幕持续结束 |
| `FLANK_MANEUVER` | `zone_id` | 绕行高程遮蔽侧翼包抄指定区域 | 到达侧翼点 / 遇阻 |
| `CALL_CAS_MARK` | `target_track_id` | 在通视条件下持续锁定照射敌目标，为友方空中 CAS 提升命中/引导窗口 | 目标摧毁 / 自身机动中断 |

### 5.3 防空雷达 / 导弹阵地（`SAM_SITE`）

| `skill_id` | 参数类型 | AFSIM 原生执行逻辑 | 完成 / 中断条件 |
|---|---|---|---|
| `EMCON_SILENT` | 无 | 强制关闭搜索与火控雷达，极大幅降低被敌方 ESM 发现和 SEAD 打击的概率 | 收到新指令 |
| `SEARCH_ACTIVE` | 无 | 开启搜索雷达并将探测航迹通过数据链共享给全体友军 | 收到新指令 / 被迫转移 |
| `ENGAGE_AIR` | `target_track_id` | 开启火控对高威胁空中目标发射地空导弹 | 目标摧毁 / 超出拦截包线 / 备弹耗尽 |
| `RELOCATE_SITE` | `zone_id` | 发射后收拢天线并转移至预备阵地（Shoot-and-Scoot），规避反辐射武器 | 到达新阵地 |
| `HOLD_FIRE` | 无 | 仅跟踪保持态势但禁止发射，待敌机进入不可逃逸杀伤区再出手 | 收到开火或静默指令 |
| `AUTO_DEFEND` | 无 | 近距末端拦截逼近本阵地的空地导弹或反辐射导弹 | 威胁拦截完毕 |

### 5.4 新兵种标准接入规范（4 步扩展，无需重构 RL 核心）

未来新增无人机（`UAV_RECON`）、自行火炮（`ARTILLERY`）或预警机（`AEW`）时，仅需：
1. 在 `joint_ops_spec.json` 注册新 `unit_type` 枚举值及其通用实体特征映射；
2. 在 AFSIM 装备模板库中定义平台类型与 4~6 个技能原语实现；
3. 在 `wsf_rl_bridge v2` 中注册该类型的 `valid_skills_mask` 判定函数；
4. 直接复用现有 Entity Attention + Pointer 网络进行微调（Fine-tune）或联合训练。

---

## 6. RL 决策层算法、网络与奖励设计

### 6.1 神经网络架构：Entity Attention + Spatial Grid CNN + Pointer Head

为同时满足**“变长异构兵种”**与**“导出为标准 ONNX 在 Python / Java / C++ 无缝推理”**两个要求，网络输入采用 **定长上限 Padding + 布尔 Mask（如 `N_f ≤ 12, N_e ≤ 16, N_z ≤ 6`）**，内部全部使用标准 ONNX 算子：

```text
  [friendly_units (N_f × D_f)] ──▶ 类型投影 MLP_type + Skill状态嵌入 ─┐
  [detected_enemies (N_e × D_e)] ─▶ 敌情特征投影 MLP_enemy ────────────┼─▶ Self-Attention Transformer (2~3层, Masked)
  [tactical_zones (N_z × D_z)] ──▶ 区域状态投影 MLP_zone ──────────────┘         │
                                                                                 ▼
  [grid_map (5 × 16 × 16)] ──────▶ 轻量级 CNN (2~3层卷积) ──────────────▶ 融合全局上下文 g_t
                                                                                 │
                ┌────────────────────────────────────────────────────────────────┴────────────────────────────────┐
                ▼                                                                                                 ▼
   [Head 1: Per-Unit Skill Head]                                                                    [Head 2: Pointer Target/Zone Head]
   · 输入: 某友方单元隐向量 h_i + g_t                                                               · 计算 query(h_i, skill) 与所有候选实体
   · 掩码: valid_skills_mask[i] (不可用技能置 -1e9)                                                   key(e_j / z_k) 的缩放点积注意力分数
   · 输出: 该单元本步选择的 skill_id                                                                · 掩码: 仅允许合法目标类型(空/地/区)
```

- **关于 `grid_map` 的 5 个空间通道（`16 × 16` 低分辨率）**：
  - 通道 0：归一化的战场地形高程；
  - 通道 1：己方地面单位有效通视/遮蔽密度；
  - 通道 2：已探测敌方防空/直瞄火力覆盖估计；
  - 通道 3：己方兵力分布热力；
  - 通道 4：夺控目标区权重分布。
- **为什么仍可导出 100% 通用 ONNX？** Padding 到最大容量 `max_friendly / max_enemies / max_zones` 后，张量形状在 ONNX 图内完全静态（如 `[B, 12, D_f]`、`[B, 16, D_e]`），Java/C++ 网关无需动态图支持即可直接用 `onnxruntime` 加载 `model.onnx`。

### 6.2 多智能体训练范式演进

| 阶段 | 范式 | 适用场景 | 优点与设计要点 |
|---|---|---|---|
| **Phase 1（首选落地）** | **分层联合指挥官（单中央策略 + MaskablePPO / 自研 Masked-Actor-Critic）** | `2 机 + 2~4 坦 + 1 防空` 空地协同 | 彻底消除异构兵种间的信用分配困难；最容易学出“空军压制防空 → 坦克推进”的跨兵种牺牲与配合。 |
| **Phase 2（体系进阶）** | **按兵种参数共享的 CTDE（如 MAPPO）+ 对手策略池自博弈** | 大规模编队、断链独立作战、强博弈对抗 | 集中式 Critic 看全量真值态势（Centralized Critic），分散式 Actor 仅看本单元局部与共享链态势，防止过拟合固定红方规则。 |

### 6.3 战役级奖励函数设计原则（继承 V2 教训）

从 `Doc/当前奖励设计.md` 吸取的教训：**绝不给单纯“存活”或“雷达开闭”直接发奖励**，采用 **战役终局主奖 + 战损交换比 + 稀缺关键协同事件 + 有界 PBRS**：

1. **终局核心胜负奖（主导梯度，量级 `±100`）**：
   - 达成战役目标（如全歼关键目标或夺控 `ZONE_ALPHA` 并守住指定时间）：`+100.0`；
   - 己方核心兵力全灭 / 关键夺控失败：`-100.0`；
   - 超时未决胜：`-30.0`（防止消极蹲守）。
2. **战役资产与交换比奖励（按平台价值加权）**：
   - 摧毁敌方防空 `SAM_SITE` / 战斗机 / 坦克分别给予 `+15 / +12 / +8`；己方对应损失扣 `-15 / -12 / -8`（防止为了抢分无脑送死）。
3. **跨兵种协同桥接事件（类似 V2 验证有效的 `WEAPON_PRESSURE`，每目标/每波次有上限，不可刷分）**：
   - `SEAD_SUPPRESSION`：友机压制或摧毁威胁防空后，友方地面或空中单元安全进入原火力区（`+3.0`）；
   - `CAS_COOP_KILL`：地面单位照射标记（`CALL_CAS_MARK`）后由空中单元完成击杀（`+3.0`）；
   - `ZONE_PROGRESS`：夺控进度净推进奖（严格按净增量计分，后退不重复给正分）。
4. **宏步时间与频繁换指令惩罚**：
   - 每宏步微弱时间成本 `-0.05`；
   - **反抖动切换惩罚**：非紧急事件下强行打断正在执行的连续技能，给予微小切换罚 `-0.1`，鼓励策略稳定执行战术意图。

---

## 7. AfsimLangChain 协同与静态契约校验器规范

### 7.1 `AfsimLangChain` 的两条工作链路

1. **推演与快速编排态**：用户通过自然语言下发任务（例如“在华北丘陵生成一个 2 架蓝机 + 3 辆蓝坦夺取东北高地、红方配置 1 套 SA 雷达防空和 2 辆伏击坦克的想定”），`AfsimLangChain` 组合标准装备库与宏剧本生成 AFSIM 场景，通过校验器后直接挂载训练好的 `model.onnx` 联合指挥官进行推演与 Cesium 展示。
2. **离线对抗扩增态（不进采样闭环）**：读取 RL 训练/评测中的**超时或败局日志**，由 `AfsimLangChain` 离线生成针对性的红方新战术变体（如防空采用间歇开机游击、坦克侧翼反冲击）或极端地形/兵力配比想定，经过人工/自动校验后纳入训练课程池与鲁棒性评测集。

### 7.2 自由度边界与静态校验器（`Contract Validator`）

为防止 LLM 破坏物理分布（Sim-to-Sim 漂移）或引发控制权打架，加载 `mission.exe` 前必须经过 `Contract Validator` 6 项硬门禁检查：

| 校验项 | 允许 LLM 自由编排 | 契约锁定（校验失败直接拦截） |
|---|---|---|
| **1. 兵力与地形想定** | 单位数量（`≤ max_friendly`）、初始坐标、地形区与夺控区位置、随机种子 | 必须包含至少 1 个受控单位与合法任务终止条件 |
| **2. 装备与物理基线** | 选配标准装备库中已校准的雷达/导弹/坦克/防空模板 | **禁止擅自修改核心物理参数**（雷达距、导弹射程、过载、移动速度与训练基线不一致） |
| **3. 控制权纯净化** | 编写非托管配角（如后勤/民航）与红方对手的原生 OODA 脚本 | **托管蓝方单位禁止挂载任何未声明的自动开火/自主机动处理器** |
| **4. 技能库完整性** | 配置单位初始默认技能 | 托管单位必须完整包含该 `unit_type` 所需的 `SkillExecutor` 组件与接口名 |
| **5. 协议参数块** | 调整 `macro_interval`（需在支持区间内） | `rl_bridge` 块版本、`spec_version`、`skill_catalog_hash` 与目标 `model_bundle` 严格匹配 |
| **6. 仿真确定性** | — | 强制检查 `multi_threading false` 与合法 `random_seed >= 1` |

---

## 8. 分阶段实施路线图与验收门槛（V3-M0 ~ V3-M4）

| 里程碑 | 核心目标 | 关键交付物 | 量化验收门槛（必须真引擎实测通过） |
|---|---|---|---|
| **V3-M0：多兵种技能原型与契约校验** | 在不接入 RL 的前提下，验证飞机+坦克+防空的技能原语在 AFSIM 2.9 中能正确受控执行 | `scenarios/joint_air_ground/` 基准模板（`2 蓝机 + 2 蓝坦 vs 1 红防空 + 2 红坦`）、技能执行脚本、静态 `Contract Validator` | 1. 单元测试与校验器拦截测试全绿；<br>2. 手写脚本按顺序触发所有 18 个技能原语，0 崩溃、0 抢控冲突；<br>3. 同种子复现 100% 轨迹一致。 |
| **V3-M1：`wsf_rl_bridge v2` 与 V3 Gym 环境** | 打通异构实体列表 + 16×16 栅格上报、事件中断步进及批量技能下发 | `wsf_rl_bridge` v2 扩展代码、`protocol/joint_ops_spec.json`、`AfsimJointCombatEnv`、**规则联合指挥官基线** | 1. 事件触发与 5s 宏定时器正常步进；<br>2. 规则指挥官基线跑通 100 局基准想定，记录胜率与平均步数作为对照标尺。 |
| **V3-M2：Entity Attention + Pointer RL 训练与 ONNX** | 训练上层联合指挥官 RL，在基准空地想定上显著超越规则指挥官基线 | `EntityAttentionPolicy`（Masked Skill + Pointer）、多进程训练管线、V3 `model_bundle`（ONNX） | 1. 未见测试种子 100 局胜率 **显著高于规则指挥官基线**（Wilson 95% 下界严格占优）；<br>2. 能观察到可解释的空地协同行为（如先敲防空再推坦克）；<br>3. ONNX 与 PyTorch 100 步轨迹误差 `< 1e-5` 且动作 0 不一致。 |
| **V3-M3：`AfsimLangChain` 集成与异构泛化** | 接通自然语言想定生成 → 校验器 → 指挥官 ONNX 推演，并测试兵力增减泛化 | `AfsimLangChain` V3 模板适配器、端到端 CLI/Demo | 1. 对不同兵力配比（如 `1机+3坦`、`3机+2坦`）零重训直接推理运行正常；<br>2. 校验器能 100% 拦截故意构造的抢控/越界违规脚本。 |
| **V3-M4：多红方策略自博弈与新兵种接入** | 引入 CTDE/对手策略池防过拟合，并验证新增 1 个兵种（如侦察无人机或火炮）的扩展成本 | 对手池课程调度器、新增兵种技能插件 | 1. 面对 `AfsimLangChain` 生成的新红方战术变体胜率不崩塌；<br>2. 新兵种按 4 步规范接入且不破坏现有推理接口。 |

---

## 9. 给其他大模型的开发纪律与本机环境基线

### 9.1 本机已验证工具链

- **引擎**：`D:/AiProjs/TwoProjs/CustomProjs/AFSIMRL/afsim2.9en/bin/mission.exe`（AFSIM 2.9.0，训练态 `-es`，推演展示态 `-rt`）
- **C++ 编译器与构建**：Visual Studio 2019（与 AFSIM 2.9 ABI 兼容）+ CMake 3.30.2
- **Python 环境**：`.venv`（Python 3.12.7 + PyTorch + `stable-baselines3` + `sb3-contrib` + `onnx` + `onnxruntime`）

### 9.2 不可逾越的开发红线

1. **严禁修改 `afsim2.9en/` 引擎源码或二进制**：所有引擎交互只能通过 `WSF_PLUGIN_PATH` 加载自研插件与合规 AFSIM 脚本实现。
2. **严禁修改同级外部 `AfsimLangGraph/` 目录**：它是独立项目的只读借鉴源；`AfsimLangChain` 接入规范与适配器在本项目或各自独立工程中实现。
3. **严禁让 LLM 进入实时步进闭环**：`AfsimLangChain` 只允许在**战前生成想定**或**离线扩增训练库**阶段运行；实时仿真与训练只跑 C++ 技能脚本与 ONNX 模型。
4. **严禁破坏 V2 既定资产**：V3 开发不得破坏已有 V2 1v1 链路（`duel_1v1.txt`、`protocol_version=1`、`tests/` 既有单元测试必须持续保持全部通过）。
5. **实证优先原则**：任何“技能有效 / 策略学会协同 / 胜率提升”的结论，必须以真引擎 `mission.exe` 多随机种子批量评估（含规则基线对照与事件统计）为唯一依据，禁止以单局成功或伪造数据下结论。
