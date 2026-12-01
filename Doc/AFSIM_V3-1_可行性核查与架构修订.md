# AFSIMRL V3-1：可行性核查与架构修订（V3-M0 前置基线）

| 项目 | 内容 |
|---|---|
| 文档版本 | v3.1（v3.0 规划的可行性勘误与 M0 细化） |
| 编制日期 | 2026-12-01 |
| 上游 | `Doc/AFSIM_V3_多兵种分层决策与LLM协同技术规划.md`（v3.0）<br>`Doc/M2-并行训练与ONNX.md`（V2 实测基线） |
| 核查对象 | `afsim2.9en`（AFSIM 2.9.0，含 `swdev/src` 源码 + 68 个 demo）<br>`wsf_rl_bridge`（V2 插件，1900+ 行）<br>`AfsimLangGraph`（阶段 47，独立只读项目） |
| 核查方法 | **源码级**核查（读实现与头文件），不以引擎文档或既往结论作为唯一依据 |
| 总体结论 | **架构方向可行**；v3.0 有 3 处断言与引擎事实不符须修订；有 3 个尖点须在写 bridge v2 之前完成 spike |
| 本文性质 | v3.0 的**勘误与前置条件**。v3.0 仍是架构总纲；两者对引擎能力的描述冲突时，**以本文为准** |
| 边界 | 本文不含实现代码，不改变任何既有资产；V2 链路与 `AfsimLangGraph` 均未被修改 |

---

## 1. 一分钟结论（TL;DR）

1. **核心思路成立**。V3 命题「飞控/规避/寻路还给 AFSIM，RL 只做跨兵种战术决策」与引擎能力高度契合：地面机动、地形遮蔽、通视判定、防空拦截链、区域定义、可中断状态机**全部是引擎原生能力**，不需要自研。

2. **三条断言必须改**（详见 §4）：
   - **R1**：v3.0 §3.2 称「AFSIM 原生保证控制权单写者互斥」——**引擎不提供任何运动仲裁或互斥机制**，多源下发为 last-writer-wins。此能力必须自研，且必须在写技能之前定好接口。
   - **R2**：v3.0 §5.2 称坦克利用「`WSF_GROUND_MOVER` / 路点图」推进——引擎**没有路点图**，只有需显式配置的 `pathfinder`；**没有坡度限制**配置项。
   - **R3**：v3.0 §7.1 以「华北丘陵」为例——本机**唯一可用地形数据是美国科罗拉多 N39/W107 的 DTED2**。目标战区无地形数据时，坦克「掩体推进 / 地形遮蔽」类技能全部退化为平地运动。

3. **三个尖点必须先 spike**（详见 §5、§6）：
   - **S1**：技能执行器放 C++ 插件内还是 AFSIM `WSF_STATE_MACHINE` 脚本（决定插件形态）。
   - **S2**：运动仲裁层设计（引擎零支持，返工成本最高）。
   - **S3**：多兵种 + DTED 场景的训练吞吐是否支撑 RL 样本需求。

4. **一条可显著降险的架构简化**：v3.0 §4.1 的「关键事件即时中断」不必新造中断机制——**把宏步长在事件后动态收缩到 1 s**，完全复用 V2 已验证的「事件回调内同步阻塞收发」模型（`RlBridgePlugin.cpp` `OnStep` 已证明可行），最坏响应延迟 1 s，零新增架构风险。

5. **V3-M0 应拆为两段**：M0-a 只做 3 个 spike（不写 C++），M0-b 在 spike 通过后定 bridge v2 接口。原 M0「手写脚本触发全部 18 个技能」的门槛保留，但执行顺序后移。

---

## 2. 核查方法与证据分级

### 2.1 为什么必须做源码级核查

v3.0 是架构规划文档，其中若干能力描述来自通用认知而非本机实测。本机 `afsim2.9en` 包含**完整 C++ 源码与头文件**，因此任何「引擎是否支持 X」的问题都能落到具体文件与行号，不应停留在「AFSIM 应该可以」。

### 2.2 证据分级

| 级别 | 含义 | 在本文中的标注 |
|---|---|---|
| A | 源码/头文件实现 + 可运行 demo 双重印证 | 原生 |
| B | 头文件 API 存在且有文档，但本机无直接调用样例 | 原生（待实测） |
| C | 只能由已有 API 组合实现，无专用组件 | 须封装 |
| D | 引擎明确无此机制 | 须自研 |
| E | 未核查 / 结论不确定 | 待核查 |

**本文所有「原生」结论均有 A 或 B 级证据；C/D 级结论同样给出来源。E 级明确标注，不在后续开发中当作既成事实使用。**

### 2.3 本次核查的覆盖边界

- 覆盖：地面机动、地形与通视、防空组件、区域与夺控、技能状态机、事件调度、控制权、异构观测与航迹、场景生成管线对接。
- 未覆盖（留待 M0-a）：烟幕/遮蔽物（`SMOKE_RETREAT` 依赖）、激光照射指示（`CALL_CAS_MARK` 依赖）、`MaskedByTerrain` 的实际计算开销、DTED 加载对单局启动时间的实际影响。

---

## 3. 引擎能力事实核查

### 3.1 地面机动

| 能力 | 判定 | 证据 |
|---|---|---|
| 地面单位路点推进 | 原生 | `WSF_GROUND_MOVER` 注册于 `afsim2.9en/swdev/src/core/wsf/source/mover/WsfMoverTypes.cpp:74`；实现 `WsfGroundMover.cpp:20-28`（`EnableTerrain(true)`、`SetIsOnGround(true)`、航路点 AGL 基准） |
| 地形跟随 | 原生 | `WsfWaypointMover.cpp` 内插地形高程后叠加 `altitude_offset` |
| 可运行样例 | 原生 | `afsim2.9en/demos/wargame/platforms/sam_launcher.txt`（`mover WSF_GROUND_MOVER`） |
| 编队/相对位置 | 原生 | `WSF_OFFSET_MOVER` / `WSF_HYBRID_MOVER` |
| **坡度/不可通行判定** | **须自研** | 全 `doc/` 无 slope limit 配置；坡度仅用于姿态贴合（`WsfWaypointMover.cpp` 内 conform-to-slope 注释段） |
| 绕障路径规划 | 须封装 | `pathfinder` 命令 + `WsfTerrainPathFinder`（A*）存在，但需在场景中显式配置 pathfinder 对象，非默认开启 |

**对 V3 的含义**：`ADVANCE_COVER` / `FLANK_MANEUVER` 的「路线生成」不能指望引擎自动算，必须由外部（技能执行器或离线）给出路点序列，引擎只负责沿线推进与地形贴合。

### 3.2 地形与通视

| 能力 | 判定 | 证据 |
|---|---|---|
| `terrain` 块（DTED0/1/2、raw_dted、GeoTIFF、DEM、bathymetry） | 原生 | `afsim2.9en/swdev/src/core/wsf/doc/terrain.rst` |
| 本机可用地形数据 | **仅 1 个区域** | `afsim2.9en/demos/coverage_demos/dted/w107/n39.dt2`（24.78 MB，N39/W107，美国科罗拉多）；写法见 `demos/coverage_demos/terrain/uav_coverage_terrain.txt:12-14` 的 `raw_dted 2 dted 39 -107 40 -106` |
| 无地形时行为 | 高程恒 0 | `WsfWaypointMover.cpp` 中 `mHeightOfTerrain = 0.0` 的默认分支；`demos/terrain_following/terrain_demo.txt` 明确提示需自备数据 |
| 传感器/通信地形遮蔽 | 原生，默认开 | `doc/receiver.rst:176-180`（`check_terrain_masking` Default on）；`terrain_masking_mode` 可切换 |
| 任意两点通视查询（含地对地、地对空） | 原生 | `WsfTerrain::MaskedByTerrain`（`afsim2.9en/swdev/src/core/wsf/source/WsfTerrain.hpp`）；脚本层 `PLATFORM.MaskedByTerrain()` |
| LOS 缓存管理器 | 原生 | `line_of_sight_manager`（`WsfLOS_Manager.hpp` + `doc/line_of_sight_manager.rst`），可缓解重复通视计算开销 |
| 植被/遮蔽层 | 原生（需数据） | `MaskedByVegetation`、`vegetation_layer_masking` |

**对 V3 的含义**：地形能力不缺，**缺的是目标战区数据**。这是方案可信度问题而非工程问题：想定战区若无 DTED/GeoTIFF，「地形遮蔽」这条战术主线不能成立。

### 3.3 防空

| 能力 | 判定 | 证据 |
|---|---|---|
| 拦截包线判定 | 原生 | `WSF_SAM_LAUNCH_COMPUTER`（`swdev/src/core/wsf_mil/source/weapon/WsfLaunchComputerTypes.cpp:59` 注册） |
| 交战脚本状态机 | 原生 | `WSF_TASK_PROCESSOR`（`WsfProcessorTypes.cpp:92-97`） |
| 可运行 SAM 样例 | 原生 | `afsim2.9en/demos/iads/platforms/red_sam_battery_tactics.txt`（含包线 `zone`、发射守卫） |
| 雷达静默/开机（EMCON） | 须封装 | **无 `emcon` 关键字**。运行期靠 `TurnSensorOn/Off`、`TurnWeaponOn/Off`、`TurnPartOn/Off`（`WsfScriptPlatformClass.cpp`）组合；语义层需自建 |
| **中途阵地转移** | 须封装 | 无原生组件；`alternate_locations` 插件仅做**开局**位置随机。中途转移 = `WSF_GROUND_MOVER` + `GoToLocation` + `TurnPartOff/On` |
| IADS 级指挥 | 原生（插件） | `bin/mission_plugins/wsf_iads_c2.dll` + `demos/iads/`、`demos/aea_iads/` |

**对 V3 的含义**：v3.0 §5.3 的 6 个防空技能中，`ENGAGE_AIR` / `HOLD_FIRE` / `AUTO_DEFEND` 可直接落在原生 TASK_PROCESSOR 上；`EMCON_SILENT` / `SEARCH_ACTIVE` / `RELOCATE_SITE` 是**脚本封装**，不是原生开关。

### 3.4 区域与夺控

| 能力 | 判定 | 证据 |
|---|---|---|
| `zone` 定义（圆形/椭圆/球/多边形/MGRS/相对） | 原生 | `WSF_ZONE`（`WsfZoneTypes.cpp:65`）+ `doc/zone.rst` |
| 平台是否在区内 | 原生 | `WsfZone::PointIsInside`（`afsim2.9en/swdev/src/core/wsf/source/WsfZone.hpp`）；脚本层 `WsfZone.PointIsInside` |
| 区域集合/动态创建 | 原生 | `WsfZoneSet`、`CreateCircular/CreatePolygonal*` |
| **区归属 / 夺控进度** | **须自研** | `doc/zone.rst` 全文无 ownership / progress / capture / contested 概念；`WsfZoneObserver` 只有颜色变更回调，**不能用于夺控判定** |

**对 V3 的含义**：`ZONE_CAPTURED` 事件、`ZONE_PROGRESS` 奖励项、`owner` / `capture_progress` 观测字段全部是自研逻辑。实现成本低（脚本或插件每宏步统计），但必须有人写，且必须定义清楚「进度」的语义（在场时长？兵力比？净增量？），否则奖励会被刷。

### 3.5 技能状态机与行为树

| 能力 | 判定 | 证据 |
|---|---|---|
| 可中断有限状态机 | 原生 | `WSF_STATE_MACHINE`（registration `WsfProcessorTypes.cpp:93`；语法 `doc/wsf_state_machine.rst`；样例 `swdev/src/core/wsf/test_mission/auto_processor/test_state_machine.txt`） |
| state 内嵌行为树 | 原生 | 同上文档，`state` 块内可含 `behavior_tree` |
| 三态行为树 | 原生 | `advanced_behavior_tree`（Running/Success/Failure，7 复合 + 4 装饰；`doc/advanced_behavior_tree.rst`） |
| 纯脚本实现，无需 C++ | 原生 | `WSF_STATE_MACHINE` 派生自 `WSF_SCRIPT_PROCESSOR` |
| **技能完成/失败回执** | **须自研** | mover 的 `TurnToHeading` / `GoToAltitude` / `GoToSpeed` 只返回 `bool accepted`，无进度查询（仅 `IsPaused()`）。收敛判定必须轮询位姿自算 |

**18 个技能原语的实现路径分类（核查结论）**：

| 类别 | 技能 | 说明 |
|---|---|---|
| 纯脚本 + 原生组件即可表达 | `CAP_PATROL` `BVR_ENGAGE` `EVADE_NOTCH` `RTB_HOLD` `ADVANCE_COVER` `HOLD_AMBUSH` `FOCUS_FIRE` `FLANK_MANEUVER` `EMCON_SILENT` `SEARCH_ACTIVE` `ENGAGE_AIR` `HOLD_FIRE` `AUTO_DEFEND` `RELOCATE_SITE` `SEAD_STRIKE` `CAS_SUPPORT` | 16 个。控制律由 `WSF_STATE_MACHINE` / `WSF_TASK_PROCESSOR` / mover 命令 / 武器命令组合实现 |
| 依赖待核查组件 | `SMOKE_RETREAT`（烟幕/红外遮蔽）、`CALL_CAS_MARK`（激光照射指示） | 本机是否有对应 sensor/effect 组件**未核查（E 级）**，列入 M0-a |
| 必须由桥接层统一提供（非技能本身） | `SKILL_DONE` / `SKILL_FAILED` 判定、技能互斥（`control_owner`）、技能切换 | 这 3 项不是「技能」，是**调度层职责**，必须集中在插件，不能散落在各脚本里 |

**这是本次核查最重要的结论**：V3 需要自研的 C++ 工作量，可能远小于「重写整个 bridge」——真正必需的是**调度层（仲裁 + 完成判定 + 异构观测打包 + 事件驱动）**，技能本体可以大量落在原生脚本。

### 3.6 事件与调度

| 能力 | 判定 | 证据 |
|---|---|---|
| 任意时刻插入一次性事件 | 原生 | `WsfSimulation::AddEvent`（`afsim2.9en/swdev/src/core/wsf/source/WsfSimulation.hpp`）；`AddEventT<T>` 模板；`WsfEvent::cDELETE` 即一次性 |
| 周期事件自续 | 原生（V2 已验证） | `RlStepEvent::Execute` 返回 `cRESCHEDULE` + `SetTime(t + Δt)`（`RlBridgePlugin.cpp`） |
| 墙钟事件 | 原生 | `AddWallEvent` / `AddWallEventT` |
| 扩展点生命周期 | 原生 | `WsfSimulationExtension`：`AddedToSimulation` / `Initialize` / `PrepareExtension` / `PlatformsInitialized` / `PendingStart` / `Start` / `Complete`（V2 仅用 3 个，`PlatformsInitialized` 是建单位表的最佳位置，当前未用） |
| 事件源：单位被毁 | 原生 | `WsfPlatformObserver`（`PlatformDamageChanged` / `PlatformBroken` / `PlatformDeleted`） |
| 事件源：新接触 | 原生 | `WsfSensorObserver::SensorDetectionChanged`、`WsfTrackObserver::SensorTrackInitiated` / `LocalTrackCorrelation` |
| 事件源：威胁告警 | 原生（V2 已有近似） | ESM 航迹 + 导弹扫描（V2 `BuildObservation` 内已有）；可提升为独立事件 |
| 事件源：区域变化 | **不存在** | `WsfZoneObserver` 仅颜色回调 → `ZONE_CAPTURED` 必须轮询 |

### 3.7 控制权与运动仲裁（**v3.0 的核心缺口**）

**事实：引擎不提供任何运动指令仲裁、所有权或互斥机制。**

| 现象 | 证据 |
|---|---|
| 运动输入有 4 类并发入口（route 定义、mover 静态命令、脚本 `GoTo*`/`TurnToHeading`/`SetLocation`、pathfinder 重算） | `doc/route.rst`、`doc/wsf_ground_mover.rst`、`WsfScriptPlatformClass.cpp`、`WsfRouteMover.cpp` |
| `GoToLocation` 会**清空并整体替换** route | `WsfRouteMover.cpp` 中 `mRoute.Clear()` + `mRoute = aRoute` 分支 |
| `SetHeading` 对 route mover **无效**（只改姿态，下次 mover Update 覆盖） | `WsfMover.cpp` 中 `SetHeading` 注释 `merely a request`，`WsfWaypointMover` / `WsfRouteMover` 均未重写 |
| `GoToSpeed` 默认**脱离 route** 外推 | `doc/script/wsfplatform.rst`（第三参数为 true 才留在 route 上） |
| 引擎自身文档声明位姿设置不与所有 mover 兼容 | `doc/script/wsfplatform.rst` 中 `.. important::` 段 |

**结论**：v3.0 §3.2 的「Single-Writer Mutex 由 AFSIM 原生保证」**不成立**。V3 必须自研仲裁层，且它必须在**任何技能实现之前**定型，否则每个技能都要返工。

推荐机制（待 spike 验证，非既成事实）：
1. 每个单位维护 `control_owner`（`RL_COMMAND` / `SKILL_INTERNAL` / `NATIVE`）+ `command_seq` 版本号；
2. 所有运动下发只走一个入口 `IssueMotion(unit, cmd, owner)`，内部做 owner 校验与版本递增；
3. 技能执行器内部只允许调用 `IssueMotion(..., SKILL_INTERNAL)`，指挥官指令调用 `IssueMotion(..., RL_COMMAND)` 并立即抢占；
4. 原生 route 仅在 `NATIVE` 单位上使用，托管单位不使用静态 route。

### 3.8 汇总

| V3 依赖项 | 判定 |
|---|---|
| 地面单位路点推进 / 地形跟随 | 原生 |
| 编队保持 | 原生 |
| 绕障路径规划 | 须封装（显式配 pathfinder） |
| 坡度/通行性判定 | 须自研 |
| 地形数据加载 | 原生，但本机仅科罗拉多一块 |
| 地形遮蔽与通视 | 原生（有数据时） |
| 雷达静默/开机 | 须封装（无 EMCON 关键字） |
| 防空拦截 | 原生 |
| 阵地转移 | 须封装 |
| 区域定义与区内判定 | 原生 |
| 区归属/夺控进度 | 须自研 |
| 可中断技能状态机 | 原生（纯脚本） |
| 技能完成/失败回执 | 须自研 |
| 运动单写者互斥 | 须自研（引擎无） |
| 事件驱动中断调度 | 原生 |
| 异构实体观测 + track_id | 原生（插件需重构） |
| 空间栅格 | 原生（纯几何计算） |
| ONNX 导出 | 原生（标准算子） |

---

## 4. v3.0 修订记录

修订按「原文 → 引擎事实 → 建议表述」给出，接手时直接替换 v3.0 对应段落。

### 4.1 R1：控制权单写者互斥（v3.0 §3.2）

- **原文**：「由 AFSIM 原生 OODA 负责该技能内部的平滑轨迹跟踪、避障、雷达指向与导弹导引，**保证控制权单写者互斥（Single-Writer Mutex）**」。
- **事实**：引擎无仲裁、无锁、无所有权；多源下发为 last-writer-wins；`GoToLocation` 直接清空 route；`SetHeading` 对 route mover 无效（§3.7）。
- **建议表述**：「技能托管平台由**桥接层仲裁器**维护 `control_owner` 与 `command_seq`，保证单一写者；AFSIM 原生 mover/sensor/weapon 只负责执行该技能内部的连续物理控制、地形贴合与导引。控制权互斥是**自研能力**，不是引擎能力。」
- **连带影响**：v3.0 §7.2 契约校验项 3（控制权纯净化）的校验对象应扩展为「托管单位既不得挂载自动交战处理器，也不得挂载静态 route」。

### 4.2 R2：坦克地形与路点图（v3.0 §5.2）

- **原文**：`ADVANCE_COVER`「利用地形高程与遮蔽路线（`WSF_GROUND_MOVER` / **路点图**）向指定区域推进」。
- **事实**：无「路点图」概念；`pathfinder` + `WsfTerrainPathFinder`（A*）存在但需显式配置；无坡度限制；路线生成不自动发生（§3.1）。
- **建议表述**：「由技能执行器按掩体目标点生成**路点序列**，`WSF_GROUND_MOVER` 负责沿线推进与地形贴合；如需绕障，在场景中显式配置 `pathfinder`。坡度/通行性判定由执行器自研（高程差分或 LOS 近似）。」

### 4.3 R3：战区地形数据（v3.0 §7.1）

- **原文**：示例「在**华北丘陵**生成一个 2 架蓝机 + 3 辆蓝坦夺取东北高地的想定」。
- **事实**：本机唯一地形数据为 `demos/coverage_demos/dted/w107/n39.dt2`（科罗拉多 N39/W107）；无地形块时高程恒 0，通视退化为平地（§3.2）。
- **建议表述**：明确「基准想定战区须落在已具备地形数据的区域；无数据战区的想定必须显式标注 `terrain_available = false`，且此时禁用依赖地形遮蔽的技能与相关奖励事件」。
- **连带影响**：`grid_map` 通道 0（地形高程）、通道 1（己方地面通视密度）在无地形时退化为常数/无意义，应置零并在 `metadata` 标注，避免 RL 学到虚假特征。

### 4.4 C1：`wsf_rl_bridge` 编译状态更正

- **v3.0 §9.1 未提及**，但核查中易误判：`bin/` 下确无 `wsf_rl_bridge.dll`。
- **事实**：V2 插件编译产物在 `afsim2.9en/swdev/src/build/Release/wsf_plugins/wsf_rl_bridge.dll`，通过 `WSF_PLUGIN_PATH` 挂载（`AfsimAirCombatEnv.reset` 显式移除该环境变量后注入）。**插件已可用，不是缺失状态。**

### 4.5 C2：`spec_version` 编号建议（v3.0 §4.2）

- **原文**：V3 `HELLO` 草案写 `spec_version: 10`；V2 当前为 `4`。
- **问题**：V2 与 V3 的观测/动作语义根本不同（定长 36 维 vs 异构实体集合），共享序列会让版本校验逻辑产生歧义。
- **建议**：V3 使用**独立序列**，`protocol_version = 2` + `spec_version = 1` 起编。校验规则改为「`protocol_version` 决定消息体解析器，`spec_version` 只在该解析器内做语义比对」。若坚持连续编号，则 v3.0 需写清 5–9 的归属，否则 10 是悬空的。

---

## 5. 风险台账

只列**会导致返工或架构推倒**的项。低风险项不复述。

### S1｜技能执行器归属（高）

| 项 | 内容 |
|---|---|
| 问题 | 技能状态机放 C++ 插件内，还是放 AFSIM `WSF_STATE_MACHINE` 脚本 |
| 为何是尖点 | mover 无完成回执（§3.5），C++ 内实现需自写收敛判据；脚本实现则原生可中断，但插件需跨语言写脚本变量下发指令 |
| 影响面 | 决定 bridge v2 的 `InputData` 结构、技能接口、调试方式、M0 工作量 |
| 倾向方案 | **技能本体留脚本（`WSF_STATE_MACHINE`），仲裁 + 观测 + 事件留插件**。理由：18 个技能中 16 个可纯脚本表达（§3.5），插件只做它必须做的 4 件事 |
| 验证方式 | §6.2 spike-2 |

### S2｜运动仲裁层（高）

| 项 | 内容 |
|---|---|
| 问题 | 引擎零支持，必须自研；且必须在技能实现前定型 |
| 为何是尖点 | 若先写技能后加仲裁，每个技能都要改调用点；`GoToLocation` 清空 route 的行为会静默破坏技能内部航线 |
| 影响面 | 全部 18 个技能、`control_owner` 观测字段、`SKILL_DONE` 语义 |
| 验证方式 | §6.2 spike-1（用最小场景证明「插件下发 + 脚本技能」不会互相覆写） |

### S3｜训练吞吐与信用分配（中高）

| 项 | 内容 |
|---|---|
| 问题 | 多兵种场景 + DTED（24.78 MB/次启动加载）+ `mission.exe` 每 episode 重启，吞吐预计显著低于 V2 1v1；宏步长把每局压到 30–60 步，样本效率要求反而更高 |
| 为何是尖点 | 若单局墙钟过高，M2 的训练轮次会从「小时级」变成「天级」，方案性价比崩塌 |
| 影响面 | 并行度设计、是否保留 DTED、是否改用长时程单进程多 episode |
| 验证方式 | §6.2 spike-3（20 局实测单局墙钟 + LOS 采样成本） |
| 备注 | 不做数字预设。v3.0 中的 30–60 步/局是设计值，不是实测值 |

### 次生风险（不单独立项，随上述三项一并处理）

- 雷达航迹 `LocationValid()` 在本场景恒 false（V2 已实测），V3 下发目标航迹仍须极坐标重建，多目标交叉时精度下降。
- `grid_map` 通道 1/2 需每宏步做「单位 × 栅格」通视采样，成本未测（列入 spike-3）。
- `WsfZoneObserver` 无几何事件，夺控判定只能轮询。

---

## 6. V3-M0 收敛版路线

### 6.1 为什么拆两段

v3.0 的 M0 要求「手写脚本按顺序触发全部 18 个技能原语、0 崩溃、0 抢控冲突」。这个门槛本身合理，但**顺序有问题**：在仲裁层与技能归属未定之前写 18 个技能，等于把 S1/S2 的风险乘以 18。

拆为：M0-a 先证伪/证实三个尖点（不写 C++），M0-b 再定 bridge v2 接口并实现。原 M0 的验收门槛完整保留，只是后移为 M0-b 的出口条件。

### 6.2 M0-a：三个 spike

**统一约束**：只新增 `scenarios/joint_air_ground/` 与 `tools/` 下的探针脚本；不修改 `wsf_rl_bridge` 现有代码；不触碰 `AfsimLangGraph`；V2 测试基线（当前 `pytest -q` 为 **43 passed**）必须保持全绿。

---

#### spike-1：运动仲裁可行性（对应 S2）

**目标**：证明「插件下发指令」与「脚本内建技能」在同一平台上不会互相覆写，且仲裁令牌可正确抢占。

**做法**：
1. 单平台场景：一个 `WSF_GROUND_MOVER` 坦克，挂一个 `WSF_STATE_MACHINE` 技能（沿 3 个路点推进，到达即置 `skill_state = DONE`）。
2. 用现有 V2 探针通道（或最小 C++ 探针）在中途下发一次「改向」指令。
3. 观察三件事：技能路点是否被清空、坦克是否真的改向、`skill_state` 是否被正确中断。

**判定标准**：
- 若原生 route 被 `GoToLocation` 清空且无法恢复 → 确认「托管单位不得使用静态 route」，仲裁层必须自己维护路点队列（记录此结论即可，不是失败）。
- 若出现指令被静默忽略（无事件、无位移） → 仲裁接口设计必须包含「指令已生效 / 被拒绝」的显式回执。

**产出**：`Doc/V3-M0a-spike1-运动仲裁结论.md`（一页，含现象与设计约束）。

---

#### spike-2：纯脚本技能语义（对应 S1）

**目标**：证明「技能原语产生的战术差异是可观测的」，并确定技能执行器的最终归属。

**做法**：
1. 在 `scenarios/joint_air_ground/` 建 `2 蓝机 + 2 蓝坦 vs 1 红防空 + 2 红坦` 基准模板（v3.0 §8 M0 要求的同一编成）。
2. 用纯 `WSF_STATE_MACHINE` + `WSF_TASK_PROCESSOR` 实现**最小技能集**：`ADVANCE_COVER`（蓝坦）、`EVADE_NOTCH`（蓝机，复用 V2 规则控制律思路）、`SEARCH_ACTIVE` / `EMCON_SILENT`（红防空）。
3. 两个对照剧本：A = 坦克先突击；B = 蓝机先压制防空、坦克后推。
4. 同种子各跑 10 局，记录胜负、关键事件时序、单位存活时间。

**判定标准**：
- 剧本 A 与 B 必须产生**统计上可区分的结局分布**（否则说明技能没有实质战术含量，V3 的决策空间是假的，需重新设计技能）。
- 全过程 0 抢控冲突、0 崩溃。
- 同种子轨迹完全一致（确定性）。

**产出**：`Doc/V3-M0a-spike2-技能语义结论.md` + 对照数据 JSON + 一页技能清单（哪些脚本化、哪些必须 C++）。

---

#### spike-3：吞吐与栅格成本（对应 S3）

**目标**：拿到真实数字，决定并行度与 DTED 取舍。

**做法**：
1. spike-2 的基准场景，分两组：带 DTED（科罗拉多）与不带地形。
2. 每组 20 局，记录：单局墙钟、`mission.exe` 启动到首个 OBS 的耗时、`mission.stderr.log` 是否为空。
3. 额外测：一次 `MaskedByTerrain` 全栅格采样（12 单位 × 256 格）的耗时；对比启用 `line_of_sight_manager` 后的耗时。

**判定标准**（阈值需在拿到数字后由用户确认，此处只给判定口径）：
- 单局墙钟 ≤ V2 1v1 的 2 倍 → 可直接沿用 `SubprocVecEnv` 并行方案。
- 单局墙钟 > 2 倍 → 必须先在「降栅格分辨率 / 降 LOS 频率 / 去 DTED / 单进程多 episode」中做取舍，再进 M2。

**产出**：`Doc/V3-M0a-spike3-吞吐实测.md` + 原始 JSON。

---

### 6.3 M0-b 的进入条件

三条全部满足才进入 M0-b（bridge v2 实现）：

1. spike-1 给出明确的仲裁接口约束（含「指令回执」语义）。
2. spike-2 证明技能集有可观测战术差异，并给出「脚本化 / 必须 C++」的技能分工表。
3. spike-3 给出吞吐数字与已确认的取舍方案。

### 6.4 与原 M0 验收门槛的映射

| v3.0 M0 门槛 | 归属 | 状态 |
|---|---|---|
| 单元测试与校验器拦截测试全绿 | M0-b | 后移 |
| 手写脚本触发 18 个技能、0 崩溃、0 抢控冲突 | M0-b（18 个技能；spike-2 先做 3 个打样） | 后移 |
| 同种子复现 100% 轨迹一致 | M0-a spike-2 / M0-b 各验一次 | 保留 |
| `scenarios/joint_air_ground/` 基准模板 | M0-a spike-2 | **前移** |
| 静态 `Contract Validator` | M0-b（spike 结论作为其规则来源） | 后移 |

---

## 7. 待决策项（阻塞 M0-a 启动）

| 编号 | 决策 | 选项 | 影响 |
|---|---|---|---|
| **D1** | 战区与地形 | (a) 基准想定搬到科罗拉多 DTED 覆盖区，立刻可跑<br>(b) 自备目标战区 DTED/GeoTIFF（需数据源）<br>(c) 接受平地地形，放弃地形遮蔽主线 | 决定 spike-2/3 的场景坐标、`grid_map` 通道 0/1 是否有意义、`ADVANCE_COVER` 技能形态 |
| **D2** | `AfsimLangGraph` 红线 | (a) 严格零侵入：只用 `deploy(render_fn=..., check_patch=...)` 注入，技能信息不进 `laydown.json`<br>(b) 允许在该项目 `schema.py` 的 `Equipment` 枚举加一个成员（约 60 行 + 注册 + 测试） | 决定 M3 的集成形态；若选 (b)，需先修订 v3.0 §9.2 红线 2 |
| **D3** | 技能执行器归属 | (a) 技能本体脚本、仲裁/观测/事件插件（本文倾向）<br>(b) 全部 C++ 插件内 | 决定 bridge v2 的体量与 spike-2 的写法 |

**D1 未定则 M0-a 无法开始**（spike-2/3 都需要确定战区坐标）。

---

## 8. 证据索引

以下路径均为 2026-12-01 核验存在的实测路径。

| 路径 | 证明什么 |
|---|---|
| `afsim2.9en/swdev/src/core/wsf/source/mover/WsfMoverTypes.cpp` | `WSF_GROUND_MOVER` / `WSF_HYBRID_MOVER` 已注册 |
| `afsim2.9en/swdev/src/core/wsf/source/mover/WsfGroundMover.cpp` | 地形跟随默认开启、AGL 基准 |
| `afsim2.9en/swdev/src/core/wsf/source/mover/WsfRouteMover.cpp` | `GoToLocation` 清空 route |
| `afsim2.9en/swdev/src/core/wsf/source/mover/WsfMover.cpp` | `SetHeading` 仅为请求 |
| `afsim2.9en/swdev/src/core/wsf/doc/wsf_ground_mover.rst` | 地面 mover 全部配置项（无坡度限制） |
| `afsim2.9en/swdev/src/core/wsf/doc/terrain.rst` | terrain 块语法 |
| `afsim2.9en/demos/coverage_demos/dted/w107/n39.dt2` | 本机唯一 DTED2（科罗拉多 N39/W107） |
| `afsim2.9en/demos/coverage_demos/terrain/uav_coverage_terrain.txt` | `raw_dted` 实际写法 |
| `afsim2.9en/swdev/src/core/wsf/source/WsfTerrain.hpp` | `MaskedByTerrain` / `MaskedByTerrainFast` |
| `afsim2.9en/swdev/src/core/wsf/doc/receiver.rst` | `check_terrain_masking` 默认 on |
| `afsim2.9en/swdev/src/core/wsf/source/WsfZone.hpp` | `WsfZone::PointIsInside` |
| `afsim2.9en/swdev/src/core/wsf/doc/zone.rst` | zone 几何语法（无归属/进度） |
| `afsim2.9en/swdev/src/core/wsf/source/processor/WsfProcessorTypes.cpp` | `WSF_STATE_MACHINE` / `WSF_TASK_PROCESSOR` 注册 |
| `afsim2.9en/swdev/src/core/wsf/doc/wsf_state_machine.rst` | 状态机语法，state 内可嵌 behavior_tree |
| `afsim2.9en/swdev/src/core/wsf/test_mission/auto_processor/test_state_machine.txt` | 可运行状态机样例 |
| `afsim2.9en/demos/iads/platforms/red_sam_battery_tactics.txt` | SAM 包线 + 发射守卫样例 |
| `afsim2.9en/demos/wargame/platforms/sam_launcher.txt` | 地面 mover 样例 |
| `afsim2.9en/swdev/src/core/wsf/source/WsfSimulation.hpp` | `AddEvent` / `AddEventT` / `AddWallEvent` |
| `afsim2.9en/swdev/src/core/wsf/source/WsfSimulationExtension.hpp` | 扩展点 7 个虚函数 |
| `afsim2.9en/swdev/src/wsf_plugins/wsf_rl_bridge/source/RlBridgePlugin.cpp` | V2 插件（单平台结构、同步阻塞、观察者范式） |
| `afsim2.9en/swdev/src/build/Release/wsf_plugins/wsf_rl_bridge.dll` | V2 插件已编译可用 |
| `AfsimLangGraph/afsim_lg/laydown/build.py`（同级外部目录） | `deploy(render_fn=, check_patch=)` 扩展点 |
| `AfsimLangGraph/afsim_lg/laydown/schema.py`（同级外部目录） | `Equipment` Literal 封闭枚举 |
| `AfsimLangGraph/afsim_lg/afsim/statics.py`（同级外部目录） | 静态类型检查（可在跑引擎前硬拦） |
| `AfsimLangGraph/afsim_lg/laydown/behavior_compiler.py`（同级外部目录） | 受控战术 → `WSF_SCRIPT_PROCESSOR` |
| `AfsimLangGraph/afsim_lg/laydown/build_ir/platforms.py`（同级外部目录） | `shooter` 组件（自动交战脚本，V3 需抑制） |

---

## 9. 时效性与复核纪律

1. **行号是快照**。本文尽量不依赖行号，只依赖文件与符号名；若必须定位，用 `Select-String` / `grep` 按符号搜索，不要按行号跳转。
2. **引擎目录只读**。`afsim2.9en/` 的任何文件均不可修改（v3.0 §9.2 红线 1 继续有效）。
3. **`AfsimLangGraph/` 只读**。本文对其的分析仅基于阅读，未做任何修改。
4. **E 级结论不得当事实用**。`SMOKE_RETREAT` 与 `CALL_CAS_MARK` 的组件支持性尚未核查；在 spike-2 之前不得在文档或代码中假定其可用。
5. **数字必须实测**。本文未给出任何吞吐、胜率、耗时数字；v3.0 中的步数/周期均为设计值。任何「可行 / 有效 / 更快」的结论必须以本机 `mission.exe` 实测为唯一依据。
6. **与 v3.0 的关系**：v3.0 仍是架构总纲与阶段划分依据；本文只修订其引擎能力断言与 M0 执行顺序。两份文档的里程碑编号统一（V3-M0 ~ V3-M4），不新增里程碑。
