# AFSIM 强化学习环境建设规划（v2.0）

| 项目 | 内容 |
|---|---|
| 文档版本 | v2.0 |
| 编制日期 | 2026-11-28 |
| 文档状态 | 已确认，待另一模型/研发团队启动 M0 实施 |
| 适用项目 | AFSIMRL |
| 基线引擎 | AFSIM 2.9.0（`D:/AiProjs/TwoProjs/CustomProjs/AFSIMRL/afsim2.9en/`） |
| 首期基准场景 | 1v1 空战对抗（1v1 Air-to-Air Combat） |
| 目标读者 | 研发工程师、强化学习算法工程师、测试与合规人员、接手实施的大模型 |

---

## 1. 版本变更说明（v1.0 → v2.0）

v1.0 规划采用“先在 Python 侧封装一次性完整仿真（`step()` = 跑完一局）+ 强绑定 `AfsimLangGraph`，后期再重构为在线插件”的路线。结合本机工具链核实结果、1v1 空战序贯决策需求以及未来“后台 AFSIM + 跨语言后端（Java/Python）+ Cesium 三维前端”的部署目标，v2.0 做出 **4 项核心架构升级**：

1. **直接构建 Step 级真在线闭环**：本机已具备 Visual Studio 2019、CMake 3.30.2 与 `afsim2.9en/bin/lib/wsf*.lib` 预编译导入库。放弃先写“假 step 的离线 episodic 环境”再推倒重来，直接基于 AFSIM 官方 C++ Simulation Extension 机制开发独立动态库 `wsf_rl_bridge.dll`，实现真正的 $\Delta t$ 步进交互。
2. **解除与 `AfsimLangGraph` 的强耦合**：`AFSIMRL` 独立成库、内置参数化场景模板与运行管理器；同级目录 `AfsimLangGraph`（`afsim_lg`）降级为 **M4 阶段可选的上游场景生成适配器（Adapter）**，避免上游未提交改动、默认射手冲突及缺少随机种子等问题阻塞 RL 核心链路。
3. **顶层内建“仿真–策略–可视化”三层解耦**：控制闭环与三维展示流彻底分离，协议与特征工程以语言无关的 `protocol/obs_action_spec.json` 为单一事实源，训练产出的 `model.onnx` 模型包在 Python、Java、C++（或未来 Cesium 三维前端系统）间 **100% 通用，零重新训练成本**。
4. **引擎侧原子化、策略与奖励在 Python 侧敏捷迭代**：C++ 插件只负责周期采样物理/传感器状态、上报错杀/发射/命中等原子事件、下发控制指令；Reward Shaping、课程调度与算法训练全留在 Python 侧，调整奖励函数无需重编 C++ 插件。

---

## 2. 核心目标、范围与本机实测基线

### 2.1 建设目标

| 目标 | 说明 |
|---|---|
| 真序贯决策 | 支持固定决策周期 $\Delta t$（默认 `1.0 s`）的多步 `reset / step` 闭环，适配现代 RL 算法（PPO/MaskablePPO 等） |
| 跨端通用性 | 训练出的 `.onnx` 模型包与 Cesium / Java / Python 三维前端彻底解耦，后台同一 AFSIM 引擎直接复用 |
| 强可复现性 | 固定 `random_seed` 与 `multi_threading false`，同种子下轨迹、事件、奖励 100% 可重复 |
| 可归因性 | 受控平台禁用默认自动行为树/自动射手脚本，所有动作均由 RL 接口注入并可追踪验证 |
| 工程非侵入 | 不修改 `afsim2.9en/` 内任何源码或二进制，通过 `WSF_PLUGIN_PATH` 动态挂载自研插件 |
| 合规安全 | 引擎、插件、场景、轨迹与衍生模型严格控制在受控环境内使用 |

### 2.2 范围界定

- **范围内**：
  - 基于 C++ Extension 的 `wsf_rl_bridge.dll` 插件与 TCP 帧协议；
  - 1v1 空战对抗纯净参数化场景模板与 4 级对手课程体系；
  - 标准化 `Gymnasium`（单智能体）与 `PettingZoo`（M4 多智能体）环境、动作掩码与原子事件奖励器；
  - 多进程并行采样训练（`SubprocVecEnv`）、基线对比与 `ONNX` 导出校验；
  - 面向 Java / Python / Cesium 的异步态势推流通道与离线 CZML 转换工具。
- **范围外**：
  - 修改、删除或在仓库内提交同级 `AfsimLangGraph/` 的任何内容（它是**只读借鉴源**：由其他项目维护并在别处修改；需要借鉴的模板/规则先复制到本项目再改）；
  - 修改 AFSIM 2.9 引擎核心源码或重新全量编译 AFSIM 引擎；
  - 使用 HLA 或 UCI/ActiveMQ（文档标注 `CUI//REL TO USA ONLY`）作为通用 RL 主通道；
  - 直接复用含 `CUI//REL TO USA ONLY` 声明的官方 `demos/air_to_air/` 脚本作为训练/交付资产；
  - 让大语言模型进入实时训练采样闭环；
  - 公有云托管训练或向公共代码仓上传引擎/插件/轨迹/模型。

### 2.3 本机实测基线（已核实路径与版本）

| 组件 | 实测路径 / 版本 | 说明与关键细节 |
|---|---|---|
| AFSIM 引擎根目录 | `D:/AiProjs/TwoProjs/CustomProjs/AFSIMRL/afsim2.9en/` | 只读，不可修改 |
| 仿真执行器 | `afsim2.9en/bin/mission.exe` | 支持 `-es`（事件步进全速，训练态）、`-rt`（实时，推演展示态）、`-fs`（帧步进）；详见 `WsfStandardApplication.cpp` |
| 预编译导入库 | `afsim2.9en/bin/lib/wsf*.lib` | 已含 `wsf.lib`、`wsf_mil.lib`、`wsf_parser.lib`、`wsf_util.lib` 等，可直接用于外部插件链接 |
| C++ SDK 与参考源码 | `afsim2.9en/swdev/src/` | 插件开发指南：`swdev/src/doc/developer/integration_guide.rst`；编译要求：`build_instructions.rst`；插件范例：`swdev/src/wsf_plugins/wsf_alternate_locations/source/WsfAltLoc.cpp` |
| C++ 编译器（主选） | **Visual Studio 2019**（`E:\Software\VS2019`） | AFSIM 2.9 官方支持编译器，确保 `WSF_PLUGIN_API_COMPILER_STRING` 与 ABI 校验通过 |
| C++ 编译器（备选） | Visual Studio 2022（`E:\Microsoft Visual Studio\2022\Enterprise`） | 仅作本机备选；M0 优先验证 VS2019 工具集 |
| 构建工具 | **CMake 3.30.2**（`E:\Software\CMake\bin\cmake.exe`） | 用于生成 VS2019 插件工程 |
| Python 运行时 | **Python 3.12.7**（`E:\Software\Python3127\python.exe`） | 用于 `afsim_rl`、Gymnasium、训练与测试 |
| 插件加载机制 | 环境变量 `WSF_PLUGIN_PATH` | 指向自研插件编译输出目录；插件必须导出 `WsfPluginVersion(UtPluginVersion&)` 与 `WsfPluginSetup(WsfApplication&)` |

---

## 3. 总体架构：仿真–策略–可视化三层解耦

### 3.1 架构拓扑

```text
┌─────────────────────────────────────────────────────────────────────────┐
│                    展示与业务层（前端技术栈可任意替换）                   │
│   Cesium 3D Web前端  ←(WebSocket / CZML)←  Java / Python 态势服务网关   │
│   (也可并行接入 AFSIM Mystic 回放 .aer 文件作工程校验)                   │
└───────────────────────────────────▲─────────────────────────────────────┘
                                    │ 异步只读态势流（EntityState / Events）
                                    │ [训练态默认关闭；推演态通过 -rt 或 CZML 开启]
┌───────────────────────────────────┴─────────────────────────────────────┐
│                   仿真层：AFSIM 2.9（mission.exe）                        │
│   训练态：mission.exe -es（超实时多进程并发）                             │
│   展示态：mission.exe -rt（1x 或倍速实时推演）                             │
│                                                                         │
│   独立 C++ 插件：wsf_rl_bridge.dll（通过 WSF_PLUGIN_PATH 动态加载）       │
│   · Application / Scenario / Simulation Extension 挂载                   │
│   · 固定周期 WsfEvent(Δt) 采集状态 + WsfObserver 捕获原子事件              │
│   · 应用机动 / 传感器 / 武器指令 + Terminate() 控制                       │
└───────────────────▲───────────────────────────────────┬─────────────────┘
                    │ 同步控制通道（TCP + 长度前缀帧）     │ [可选推理直连]
                    │ 严格遵循 protocol/obs_action_spec.json               │
┌───────────────────┴───────────────────────────────────▼─────────────────┐
│                 决策与训练层（afsim_rl，Python / ONNX）                   │
│   · 训练态：AfsimAirCombatEnv(gymnasium.Env) + SubprocVecEnv + RL算法    │
│   · 推理态：model_bundle/（model.onnx + obs_action_spec.json + meta）    │
│   · 场景引擎：scenarios/air_to_air_1v1/ 参数化生成 + 唯一 run_dir 管理    │
└─────────────────────────────────────────────────────────────────────────┘
```

### 3.2 跨语言与 Cesium 前端通用性保证（4 条硬性契约）

针对“**用 AFSIM 训练好的模型，未来前端改为 Java / Python / Cesium 三维显示，后端依然是 AFSIM 引擎，模型是否通用**”这一核心诉求，架构上通过以下 **4 条硬性契约** 保证 **100% 通用**：

1. **控制链与显示链彻底隔离**：
   - 强化学习模型 $\pi(a \mid s)$ 的输入输出只与后台 AFSIM 仿真状态和动作接口绑定。
   - Cesium / Java / Python 前端仅作为**只读态势渲染层**（接收实体经纬高、姿态、雷达开关、导弹轨迹与交战事件）和可选的宏观启停控制器，**绝不参与观测特征计算或步进阻塞**。
2. **语言无关的单一事实源（`protocol/obs_action_spec.json`）**：
   - 所有观测向量维度、字段顺序、物理单位、坐标系、归一化上下界、角度 $\sin/\cos$ 编码、威胁槽位排序/padding 规则、动作空间与掩码索引、决策周期 $\Delta t$ 全部在 `protocol/obs_action_spec.json` 中版本化定义。
   - 训练侧、推理侧与 C++ 插件共同校验 `spec_version`，杜绝“换了 Java/Python 网关后特征口径漂移”。
3. **标准化 ONNX 模型交付包（`model_bundle/`）**：
   - 训练完成后导出标准化产物包：
     - `model.onnx`（输入：`obs`、`action_mask`；输出：`action_logits` / `action`）；
     - `obs_action_spec.json`（契约快照）；
     - `metadata.json`（AFSIM 版本、场景模板版本、$\Delta t$、训练随机种子与评估指标）。
   - 同一份 `model.onnx` 可无缝运行在 Python 推理服务、Java（ONNX Runtime Java）或直接嵌入 C++ 插件（ONNX Runtime C++）中。
4. **训练态与推演态共用核心，严守 Sim-to-Sim 一致性红线**：
   - 训练时使用 `mission.exe -es` 全速运行；Cesium 实时推演时切换为 `mission.exe -rt`，底层平台动力学、传感器、武器模型与 $\Delta t$ 完全一致。
   - **唯一会破坏通用性的原因**是随意修改后台 AFSIM 的气动/雷达/导弹参数或改变 $\Delta t$（导致策略面对不同的物理转移概率 $P(s'|s,a)$）；任何此类变更必须升版 `spec_version` 并重新校准或微调模型。

---

## 4. 首期基准场景设计：1v1 空战对抗

### 4.1 为何不直接复用官方 Demo，而要自建纯净参数化模板

- 官方 `afsim2.9en/demos/air_to_air/1v1.txt` 文件头标注 `CUI//REL TO USA ONLY`，且内嵌复杂的 Brawler 行为树（`assessment`、`behavior_tree`、`FileIO` 日志脚本），默认行为会与 RL 动作抢占控制权，导致奖励无法归因。
- 因此在 `scenarios/air_to_air_1v1/` 下基于 AFSIM 2.9 通用核心语法自建**纯净、可控、参数化**的 1v1 模板：
  - **运动学模型**：首期使用 `WSF_AIR_MOVER`（单步极快、航向/高度/速度指令直接可控、适合高吞吐 RL 采样）；代码结构预留升迁至 `WSF_P6DOF_MOVER` / `WSF_SIX_DOF_MOVER` 的接口。
  - **载荷配置（红蓝对称或可控非对称）**：
    - 机载雷达（前向视场角约束、探测距离上限、扫描周期）；
    - 中距空空导弹（如每机固定 `4` 枚、发射冷却时间、最大/最小射程与离轴角包线）；
    - 雷达散射截面（RCS）与基础红外特征、最低安全高度与战场边界（如 `150 km × 150 km`）。
  - **RL 受控平台纯净化**：蓝方受控平台**不挂载**任何自动交战/自动规避脚本处理器，机动、雷达开关与武器发射 100% 由 `wsf_rl_bridge.dll` 驱动。

### 4.2 对手课程体系（4 级渐进）

| 课程等级 | 对手策略描述 | 训练目的 |
|---|---|---|
| **L0：巡航靶机** | 固定航向、高度与速度巡航，不开火不规避 | 验证控制链路、雷达截获、进入包线与命中逻辑正确性 |
| **L1：基础追踪机** | 开启雷达，探测到目标后朝目标追踪并直线迎头 | 训练基础占位、抢占高度/能量优势与视距外先敌发射 |
| **L2：规则战术机** | 具备视距外发射、探测到导弹逼近时执行置尾/大角度规避机动 | 训练导弹规避（Notch/Crank）、二次接战与弹药管理 |
| **L3：历史策略池 / 自博弈** | 从过往检查点池抽样策略驱动红方（支持双机对称协议） | 消除针对固定规则的过拟合，提升博弈鲁棒性 |

### 4.3 参数化随机初始化

每个 episode 启动前，Python `ScenarioGenerator` 根据当前 `seed` 确定性采样初始条件并渲染独立场景文件（写入该 episode 专属 `run_dir`）：
- 双方初始间距：$[45\text{ km}, 95\text{ km}]$；
- 初始相对航向偏移与初始方位角：在可控范围内扰动（支持迎头、交叉、侧翼切入构型）；
- 初始飞行高度：$[4000\text{ m}, 10000\text{ m}]$；
- 初始空速：$[220\text{ m/s}, 320\text{ m/s}]$；
- 固定注入 `random_seed <seed>` 与 `multi_threading false`。

---

## 5. 环境接口契约（1v1 空战 v1）

### 5.1 时钟与 Gym 接口

- **决策步长 $\Delta t$**：默认 `1.0 s`（可在 `obs_action_spec.json` 与场景 `rl_bridge` 块中配置，建议 `0.5 s` ~ `2.0 s`）。
- **单局步数上限**：`max_steps = 300`（对应 `300 s` 空战交战窗口）。
- **接口形态**：
  - M1–M3：`AfsimAirCombatEnv(gymnasium.Env)`，标准 `obs, info = env.reset(seed=...)` 与 `obs, reward, terminated, truncated, info = env.step(action)`。
  - M4 扩展：复用同一套单机观测/动作定义，包装为 PettingZoo `ParallelEnv` 支持红蓝双侧同时学习。

### 5.2 观测空间（Observation v1）

所有特征由 C++ 插件在相同语义下采集并按 `obs_action_spec.json` 规范归一化到 `[-1, 1]` 或 `[0, 1]`，所有角度采用 $(\sin, \cos)$ 编码消除 $\pm 180^\circ$ 跳变。默认支持**基于传感器航迹的局部可观测（POMDP）**，同时在配置中保留调试期“真值对照字段”（仅用于评估或 Critic 特权信息，不进入可部署策略输入）。

| 分组 | 字段列表 | 维度 | 说明 / 归一化规则 |
|---|---|---|---|
| **自机状态（Ownship）** | 相对战场中心 $(x, y)$ 归一化、高度 $h/h_{\max}$、空速 $v/v_{\max}$、航向 $(\sin\psi, \cos\psi)$、俯仰/爬升角、横滚角、剩余燃油比例、剩余导弹数比例、雷达开关标志、发射冷却进度、在飞己方导弹比例、被敌方照射/告警标志 | 14 | 全部标量严格裁剪至 $[-1, 1]$ 或 $[0, 1]$ |
| **主目标感知态（Target Track）** | `has_track`（0/1）、目标相对距离 $d/d_{\max}$、天线偏离角 ATA $(\sin, \cos)$、目标进入角 AA $(\sin, \cos)$、高度差 $\Delta h / \Delta h_{\max}$、接近率 $v_c / v_{c,\max}$、目标速度估计 $v_t / v_{\max}$、航迹龄期 `track_age / max_age` | 10 | 无有效航迹时 `has_track=0`，其余槽位清零（保留上一已知值需显式经 `track_age` 体现） |
| **来袭导弹威胁槽位（Threats × $K=2$）** | 每槽位：`active`（0/1）、来袭距离、来袭方位 $(\sin, \cos)$、接近率 | $2 \times 5 = 10$ | 按威胁距己方由近到远排序，不足补零 |
| **环境/时序上下文** | 剩余步数比例 `(max_steps - step) / max_steps`、距战场边界最近归一化距离 | 2 | 引导策略感知边界与时间窗 |

> 合计核心策略输入向量固定为 **36 维 `float32`**（可在 `obs_action_spec.json` 中版本化微调，但一经锁定训练即不可随意变动）。

### 5.3 动作空间（Action v1，离散宏指令 + Action Mask）

首期推荐 `MultiDiscrete([5, 3, 3, 2, 2])` 组合离散宏动作（总分支清晰，天然适配 `sb3-contrib` 的 `MaskablePPO`，收敛远稳于初期大维度连续空间）：

| 动作维度 | 离散选项 | 引擎映射语义 |
|---|---|---|
| **航向增量 $\Delta\psi$**（5 档） | `{-45°, -15°, 0°, +15°, +45°}` | 基于当前航向计算目标航向并调用平台 Mover 转向接口 |
| **高度增量 $\Delta h$**（3 档） | `{-1000 m, 0 m, +1000 m}` | 裁剪至安全飞行高度 `[1000 m, 14000 m]` 后下发目标高度 |
| **速度档位**（3 档） | `{减速巡航, 保持当前, 加速接敌}` | 映射到对应目标空速区间 `[180 m/s, 420 m/s]` |
| **雷达控制（EMCON）**（2 档） | `{关闭雷达, 开启雷达}` | 控制平台主搜索/火控雷达传感器启停 |
| **武器发射**（2 档） | `{不发射, 发射 1 枚中距弹}` | 对当前主航迹发射 1 枚空空导弹 |

### 5.4 动作掩码（Action Mask，硬约束）

- **航向/高度超限保护**：接近高度上下限或战场硬边界时，屏蔽继续越界方向（或触发越界终止）。
- **武器发射硬掩码（满足任一即屏蔽“发射”）**：
  1. `has_track == 0`（无有效目标航迹）；
  2. 剩余弹药 `ammo_left <= 0`；
  3. 导弹发射冷却未结束（`cooldown > 0`）；
  4. 己方在飞未结束导弹数量已达上限（如 `max_in_flight = 2`）；
  5. 超出导弹物理发射包线（如大于最大射程或小于最小安全射程）。

### 5.5 原子事件与奖励函数（Reward v1）

**C++ 插件上报错杀/交互原子事件列表**：
- `TARGET_DETECTED`（首次探测/重新截获）
- `TRACK_LOST`（航迹丢失）
- `WEAPON_FIRED`（己方/敌方发射）
- `WEAPON_HIT`（命中目标）
- `WEAPON_MISSED`（导弹脱靶/自毁）
- `OWN_KILLED`（己方被击毁）
- `ENEMY_KILLED`（敌方被击毁）
- `OUT_OF_BOUNDS`（飞出战场禁区）
- `CRASHED`（撞地/低于最小安全高度）
- `TIME_UP`（达到 `end_time`）

**Python 侧奖励分解结构（所有分量记录至 `info["reward_components"]`）**：
```text
total_reward =
    terminal_reward        # ENEMY_KILLED: +100.0; OWN_KILLED / CRASHED / OUT_OF_BOUNDS: -100.0; 双杀/平局按配置
  + w_track  * r_track     # 持续保持有效目标照射/跟踪微弱正奖励
  + w_angle  * r_angle     # 有利占位（低 ATA 指向目标 + 合理侧倾角 Crank）
  + w_energy * r_energy    # 高度/速度能量优势引导（幅度严格远小于终局分）
  - w_ammo   * r_ammo      # 每次发射微弱弹药成本（防止无脑倾泻导弹）
  - w_step   * 1.0         # 极小时间步惩罚（避免消极绕飞拖延）
```

> 约束：所有 shaping 分量单局累计绝对值上限必须严格小于终局胜负分（例如不超过 $\pm 20$），防止智能体“刷占位分而不交战”。

### 5.6 终止条件（`terminated` vs `truncated`）

| 条件 | Gym 标志 | 说明 |
|---|---|---|
| `ENEMY_KILLED` / `OWN_KILLED` | `terminated = True` | 交战分出胜负或同归于尽 |
| `CRASHED` / `OUT_OF_BOUNDS` | `terminated = True` | 飞行安全或战场边界硬违规 |
| 达到 `max_steps` / `end_time` | `truncated = True` | 正常交战窗口结束，未分胜负 |
| IPC 超时 / `mission.exe` 异常退出 | `truncated = True` | 标记 `info["error"]`，释放端口并清理进程 |

---

## 6. C++ 插件与通信协议设计（`cpp_plugin/` & `protocol/`）

### 6.1 插件扩展点设计

参考 `afsim2.9en/swdev/src/wsf_plugins/wsf_alternate_locations/source/WsfAltLoc.cpp` 与 `WsfAltLocSimulationExtension.cpp`：

1. **插件导出入口**：
   - `WsfPluginVersion(UtPluginVersion&)`：写入 `WSF_PLUGIN_API_MAJOR_VERSION`、`WSF_PLUGIN_API_MINOR_VERSION`、`WSF_PLUGIN_API_COMPILER_STRING`。
   - `WsfPluginSetup(WsfApplication&)`：向 `WsfApplication` 注册 `rl_bridge` 扩展。
2. **Scenario Extension（输入解析）**：
   - 支持在场景 `.txt` 中配置 `rl_bridge ... end_rl_bridge` 块：
     - `host`（默认 `127.0.0.1`）与 `port`（必填或由命令行/环境变量覆盖，便于多进程并行）；
     - `step_interval <time>`（控制步长 $\Delta t$，默认 `1.0 s`）；
     - `controlled_platforms <name...>`（受 RL 接管的平台列表，支持 1v1 单控或双控）；
     - `telemetry_enabled <bool>` 与 `telemetry_port <int>`（可选态势推流开关，训练期默认 `false`）。
3. **Simulation Extension（运行时控制与事件捕获）**：
   - `AddedToSimulation()` 时：
     - 绑定 `WsfObserver` 回调（平台摧毁、传感器探测/丢失、武器发射/命中/脱靶），将事件缓存入当前步的原子事件队列；
     - 向仿真事件调度器投递首个周期控制事件 `RlStepEvent`（继承 `WsfEvent`）。
   - 每个 `RlStepEvent::Execute()` 触发时（仿真恰好暂停在当前事件执行栈内，天然零竞态）：
     1. 采集受控平台状态、传感器航迹与威胁信息，清空并打包本步原子事件队列；
     2. 若开启态势推流，向异步非阻塞队列写入一帧态势快照；
     3. 判断是否触发终止条件；若未终止，向 Python 端发送 `OBS` 帧并阻塞等待 `ACT` 帧；
     4. 解析 `ACT` 帧中的控制指令，调用平台 `WsfMover`（航向/高度/速度）、`WsfSensor`（开/关）与 `WsfWeapon`（向目标航迹发射）C++ 接口；若收到 `TERMINATE`，调用 `GetSimulation().Terminate()`；
     5. 返回下一次调度时间 `aSimTime + mStepInterval`。

### 6.2 同步控制通道协议（Wire Protocol v1）

- **传输层**：本地 TCP 回环（`127.0.0.1:<port>`），Python `RunManager` 为每个并发 worker 预先分配空闲端口并通过场景参数或环境变量传入，支持 `SubprocVecEnv` 无冲突并行。`cpp_plugin/` 将通信层抽象为 `ITransport` 接口：M0/M1 默认使用本地 TCP（调试直观、跨语言通用）；若 M0/M2 实测单步 TCP RTT $> 2\text{ ms}$ 成为训练瓶颈，M2 可在保持帧协议与仿真逻辑不变的前提下切换为 Windows 命名共享内存（`CreateFileMapping` + Event）后端。
- **成帧格式**：`[4 字节 uint32 大端长度] + [UTF-8 JSON 负载]`（协议边界抽象良好，后续如需极限降低序列化开销可无缝替换为 MsgPack/Protobuf）。
- **消息类型**：
  1. `HELLO`（Plugin → Python）：`protocol_version`, `spec_version`, `afsim_version`, `seed`, `platforms`。
  2. `HELLO_ACK`（Python → Plugin）：校验版本匹配后确认开始，不匹配直接报错退出。
  3. `OBS`（Plugin → Python）：`step_idx`, `sim_time`, `done`, `done_reason`, `obs_raw`, `obs_vec`, `action_mask`, `events`。
  4. `ACT`（Python → Plugin）：`step_idx`, `cmd`（`"STEP"` / `"TERMINATE"`）, `action`（整数数组）。
  5. `ERR`（双向）：异常码与诊断消息。
- **超时与鲁棒性**：Socket 启用 `TCP_NODELAY`；Python 侧设置单步 `recv` 超时（如 `10 s`），超时或进程非正常退出时自动 `kill` 残留 `mission.exe`、回收目录日志并将当前 episode 标记为 `truncated=True`。

### 6.3 异步态势通道（面向 Java / Python / Cesium 三维显示）

训练时该通道关闭以保证最高仿真吞吐；推演/回放时启用以下两种标准输出方式之一：

1. **实时推流模式（配合 `mission.exe -rt`）**：
   - 插件在独立非阻塞工作线程通过 UDP/TCP/WebSocket（或启用 AFSIM 原生 `dis_interface` 发送标准 DIS EntityState / Fire / Detonation PDU）发送实时态势帧：
     - `sim_time`、各平台/导弹 `id`、`side`、`type`、`lat/lon/alt`、`yaw/pitch/roll`、`speed`、`radar_on`、`alive` 及本帧交战事件。
   - **Java（Spring Boot / Netty）或 Python（FastAPI）后端网关**接收该态势流，直接通过 WebSocket 广播给 **Cesium 前端**渲染三维飞机、雷达锥、导弹尾迹与爆炸特效。
   - **交互式推演时序控制**：若 Cesium `-rt` 推演需要支持前端人工暂停、单步推进或动态调倍速，可复用 AFSIM 2.9 原生 `WsfSimulation::SetTimeParameters` / `Pause` / `Resume` / `PauseAndRequestAdvance`（已核实位于 `WsfSimulation.cpp:953-1018`）；训练态（`-es`）仍保持 `RlStepEvent` 直接同步阻塞，不引入时钟源竞态。
2. **离线回放模式（CZML + `.aer`）**：
   - 推演或评估结束产生精简轨迹文件 `telemetry.jsonl`；
   - 提供转换器 `afsim_rl/telemetry/to_czml.py` 一键输出标准 **Cesium CZML** 文档，前端无须后台在线即可实现三维时间轴拖动回放；同时支持开启 `event_pipe` 输出 `.aer` 供 AFSIM Mystic 做工程级交叉校验。

---

## 7. 推荐工程目录结构

```text
D:/AiProjs/TwoProjs/CustomProjs/AFSIMRL/
├── afsim2.9en/                      # [只读] AFSIM 2.9.0 引擎、预编译库、源码与文档
├── zip/                             # [只读] 原始源码归档
├── Doc/
│   ├── AFSIM强化学习环境建设规划.md   # 本文档（v2.0 总规划）
│   ├── M0-探针报告.md               # [M0 交付] 编译、加载、确定性与控制 API 实测报告
│   └── ...                          # 各阶段验收报告
├── protocol/                        # [跨语言单一事实源]
│   ├── obs_action_spec.json         # 观测/动作/掩码/归一化/坐标系契约 v1
│   └── wire_protocol.md             # 控制帧 & 态势帧字节协议规范
├── cpp_plugin/                      # [独立 C++ 插件工程，不改 afsim2.9en]
│   ├── CMakeLists.txt               # VS2019 + 链接 afsim2.9en/bin/lib/wsf*.lib
│   ├── include/
│   └── src/                         # PluginEntry / ScenarioExt / SimExt / TcpClient / ControlApi
├── scenarios/                       # [独立参数化场景模板]
│   └── air_to_air_1v1/
│       ├── platforms/               # 红蓝战斗机、雷达、中距空空弹定义（基于核心组件）
│       ├── templates/               # 参数化主模板（Jinja2 / Python 模板）
│       └── baselines/               # 固定种子最小回归想定
├── afsim_rl/                        # [Python RL 工程包]
│   ├── __init__.py
│   ├── protocol/                    # Spec 加载器、帧编解码、本地 TCP 服务
│   ├── scenario/                    # 1v1 参数化场景生成、课程配置、唯一 run_dir 管理器
│   ├── env/                         # AfsimAirCombatEnv (Gymnasium) & 并行封装
│   ├── rewards/                     # 原子事件奖励函数与权重配置
│   ├── inference/                   # ONNX 导出、bundle 打包、Python/ONNX 校验与推理服务
│   ├── telemetry/                   # 态势帧解析、CZML 导出器、WebSocket/DIS 转发桥
│   ├── adapters/                    # [M4 可选] AfsimLangGraph 只读想定适配器
│   └── train/                       # 基线（随机/规则）、MaskablePPO 训练与多种子评估
├── tests/                           # 分层自动化测试（L0 ~ L4）
└── workspace/
    └── runs/                        # 按实验/episode 隔离的运行产出（禁止复用旧目录）
```

---

## 8. 分阶段实施计划与量化验收门（M0 → M4）

### M0：工具链与最小插件探针（当前待启动的首个阶段）

- **目标**：验证本机 VS2019 + CMake 能编译出被 `mission.exe` 成功加载的最小 DLL，摸清 C++ 控制 API（转向/高度/变速/雷达/开火/终止）与单步耗时、确定性边界。
- **主要任务**：
  1. 搭建 `cpp_plugin/` 最小 CMake 工程，使用 **VS2019** 工具集链接 `afsim2.9en/bin/lib/`，编译产出 `wsf_rl_bridge.dll`。
  2. 通过设置 `WSF_PLUGIN_PATH` 运行 `mission.exe -es`，确认插件无版本/编译器告警并成功触发 `AddedToSimulation()` 与周期 `WsfEvent`。
  3. 编写 1v1 最小纯测试场景（1 蓝 vs 1 红靶机），验证 C++ 侧正确读取平台位姿/雷达航迹、下发 `TurnToHeading` / `GoToAltitude` / `GoToSpeed` / 雷达开关 / `Fire` 指令以及 `Terminate()`。
  4. 实测单局无插件 vs 挂载插件的仿真耗时、单步本地 TCP RTT 延迟分布（`P50 / P95 / P99`）及 `random_seed` + `multi_threading false` 下的确定性（纳入 `Doc/M0-探针报告.md`）。
- **交付物**：`cpp_plugin/` 最小骨架、`scenarios/air_to_air_1v1/` 最小探针场景、`Doc/M0-探针报告.md`。
- **阶段验收门（Exit Criteria）**：
  - `mission.exe` 通过 `WSF_PLUGIN_PATH` 加载 `wsf_rl_bridge.dll` 成功且退出码为 `0`（不修改 `afsim2.9en/` 内任何文件）；
  - 同种子 + `multi_threading false` 连续运行 3 次，每步采集的状态与事件序列 100% 逐字段一致；
  - 实测 C++ 侧转向、变速、开火、终止指令均在仿真中产生可观测效果。

### M1：1v1 Step 级闭环 MVP

- **目标**：实现完整协议栈与 `AfsimAirCombatEnv(gymnasium.Env)`，跑通真正的 `reset / step` 多步交互。
- **主要任务**：
  1. 固化 `protocol/obs_action_spec.json`（v1）与 `protocol/wire_protocol.md`（v1）。
  2. 完善 `cpp_plugin/`：完整 36 维特征采集、原子事件捕获、Action Mask 计算与 TCP 同步状态机。
  3. 构建 `afsim_rl/scenario/`（唯一 `run_dir`、端口分配、L0/L1 对手模板）与 `afsim_rl/env/`（Gymnasium 环境、进程生命周期守护、超时/崩溃恢复）。
  4. 实现 `afsim_rl/rewards/` 与 L0–L2 自动化测试。
- **交付物**：`protocol/` v1、完整 `wsf_rl_bridge.dll`、`AfsimAirCombatEnv`、随机与规则基准脚本、`tests/`（契约/环回/稳定性测试）。
- **阶段验收门（Exit Criteria）**：
  - 连续执行 **1000 个 step**（跨多局 reset）无死锁、无内存泄漏、无端口冲突与僵尸 `mission.exe` 残留；
  - `gymnasium.utils.env_checker.check_env` 通过；
  - 人为注入进程超时/断开，Python 环境能正常回收并 `truncated=True` 恢复；
  - 同种子、同动作序列重放 3 次，全轨迹与累计奖励误差为 `0`。

### M2：并行训练与 ONNX 跨端推理闭环

- **目标**：完成多进程并发训练，在 L0–L2 对手上取得稳定超越规则基线的胜率，并交付跨语言通用 ONNX 模型包。
- **主要任务**：
  1. 使用 `SubprocVecEnv` 实现多核并发采样（训练期关闭冗余 `.evt`/`.aer` I/O 以最大化吞吐）。
  2. 基于 `MaskablePPO` 训练 1v1 空战策略，接入 L0 → L1 → L2 课程学习与奖励消融实验。
  3. 实现 `afsim_rl/inference/`：导出 `model.onnx`，打包 `model_bundle/`，提供独立 Python/ONNX 推理服务并做数值一致性校验。
  4. 多随机种子评估（报告胜率、击杀比、平均交战时长、平均用弹数、硬违规率及置信区间）。
- **交付物**：`afsim_rl/train/` 训练与评估流水线、`model_bundle/` 交付包、M2 实验与消融报告。
- **阶段验收门（Exit Criteria）**：
  - 至少在 5 个独立未见评估种子上，学习策略对 L1/L2 对手胜率显著高于随机与简单规则基线，且硬能力违规（越界/坠毁/无效发射）为 `0`；
  - **一致性硬门禁**：同一场景与随机种子下，训练态 PyTorch 策略与脱离训练框架的 `model.onnx` 独立推理，连续 100 步动作完全一致（logits 最大绝对误差 $< 10^{-5}$）。

### M3：三维态势解耦对接（Java / Python + Cesium）

- **目标**：验证“后台 AFSIM + 训练好的 ONNX 模型，前端采用 Cesium 三维显示（经由 Java/Python 网关）”全链路贯通。
- **主要任务**：
  1. 在插件与 `afsim_rl/telemetry/` 中启用实时异步态势流（UDP/WebSocket 态势帧或原生 DIS 接口）与离线 **CZML 转换器**。
  2. 提供轻量级推演网关示例（Python FastAPI WebSocket 服务 + 面向 Java 后端的协议/ONNX 接入示例说明）。
  3. 搭建最小 Cesium 3D 验证页面：加载 `model.onnx` 驱动 `mission.exe -rt` 实时推演，三维渲染红蓝战机轨迹、航向姿态、雷达扫描包络与导弹发射/命中效果；可选通过 `SetTimeParameters` / `Pause` / `Resume` 支持前端人工暂停、单步与倍速控制，并在态势界面展示 AI 推荐动作（人机协同决策辅助）；同步导出 `.aer` 在 Mystic 中校验一致。
- **交付物**：态势推流模块、`to_czml.py`、最小 Cesium 3D 演示页面与跨语言接入指南（`Doc/M3-跨语言与Cesium对接指南.md`）。
- **阶段验收门（Exit Criteria）**：
  - 同一 `model_bundle/` 在 `mission.exe -rt` 实时模式下稳定驱动蓝方与红方交战，Cesium 前端流畅显示三维态势，控制闭环无掉帧卡顿；
  - 支持将任意评估局轨迹一键转为 `.czml` 离线回放，与 Mystic `.aer` 轨迹位置/事件时间戳对齐。

### M4：多智能体扩展与生态适配

- **目标**：将框架平滑扩展到 2v2 / $N$v$M$ 编队空战与自博弈，并按需接入上游 `AfsimLangGraph` 生成的复杂想定。
- **主要任务**：
  1. 在 `obs_action_spec` 中启用友机槽位与多目标槽位（padding + mask），封装 PettingZoo `ParallelEnv` 与自博弈对手池（L3）。
  2. 实现 `afsim_rl/adapters/afsim_lg_adapter.py`：只读导入 `AfsimLangGraph` 生成的想定，剥离冲突的默认射手脚本并注入 `rl_bridge` 块，作为泛化测试场景库。
- **阶段验收门（Exit Criteria）**：
  - 2v2 场景可稳定完成自博弈采样与训练；
  - 能通过只读适配器批量运行上游生成的测试想定并输出评估报告。

---

## 9. 给下一位执行模型 / 工程师的 M0 起步清单

接手本规划后，请严格按以下顺序开展 **M0**：

1. **只读核查插件编译范例与 API**：
   - 阅读 [integration_guide.rst](file:///d:/AiProjs/TwoProjs/CustomProjs/AFSIMRL/afsim2.9en/swdev/src/doc/developer/integration_guide.rst) 与 [WsfAltLoc.cpp](file:///d:/AiProjs/TwoProjs/CustomProjs/AFSIMRL/afsim2.9en/swdev/src/wsf_plugins/wsf_alternate_locations/source/WsfAltLoc.cpp)，确认 `WsfPluginVersion`、`WsfPluginSetup`、`WsfScenarioExtension`、`WsfSimulationExtension` 的头文件与导出宏。
   - 检查 `afsim2.9en/swdev/src/core/` 与 `afsim2.9en/swdev/cmake/` 下头文件包含路径与编译器宏定义（特别核对 `WSF_PLUGIN_API_COMPILER_STRING`）。
2. **用 VS2019 + CMake 构建最小插件**：
   - 使用 `E:\Software\CMake\bin\cmake.exe` 搭配 VS2019 生成器（`-G "Visual Studio 16 2019" -A x64`），仅链接 `afsim2.9en/bin/lib/` 下的必要导入库，产出一个最小 `wsf_rl_bridge.dll`。
   - **禁止**把 DLL 直接拷贝进 `afsim2.9en/bin/`；始终在运行时设置环境变量 `WSF_PLUGIN_PATH=<cpp_plugin_output_dir>` 验证加载。
3. **验证核心空战控制 C++ API**：
   - 核实 `WsfAirMover`（航向/高度/速度设置）、`WsfSensor`（开启/关闭与局部航迹读取 `WsfTrackManager`）、`WsfWeapon`（`Fire` 调用及返回值）、`WsfObserver`（探测/发射/命中/毁伤事件）以及 `WsfSimulation::Terminate()` 的准确签名与行为。
4. **运行 M0 确定性探针**：
   - 搭建 1v1 最小纯文本场景，测试 `mission.exe -es` 退出码、插件日志输出、单步本地 TCP RTT 耗时（并预留 `ITransport` 接口抽象），以及连续 3 次同种子同输出校验，完成后产出 `Doc/M0-探针报告.md` 并汇报，再进入 M1。

---

## 10. 测试分层、风险台账与合规红线

### 10.1 测试分层

| 层级 | 测试内容 | 是否依赖引擎 | 执行阶段 |
|---|---|---|---|
| **L0 单元测试** | `obs_action_spec` 解析、归一化边界、动作掩码、原子事件奖励计算、CZML 格式校验 | 否 | M1 起常驻 |
| **L1 契约与环回测试** | TCP 长度前缀编解码、Mock 插件 ↔ Python `Env` 状态机、超时/断连异常处理 | 否 | M1 起常驻 |
| **L2 引擎集成与压测** | `WSF_PLUGIN_PATH` 加载、1v1 控制指令生效验证、同种子确定性、1000-step 稳定性 | 是 | M0–M1 |
| **L3 跨端模型一致性** | PyTorch 模型 vs `model.onnx`（Python / Java / C++）同输入输出对齐校验 | 否/是 | M2–M3 |
| **L4 评估与回归集** | 多种子胜率基准、课程验收、`-rt` 模式 Cesium 实时推演与 `.aer` 对照 | 是 | M2–M4 |

### 10.2 风险与缓解措施

| 风险 | 影响 | 缓解措施 |
|---|---|---|
| 插件编译器版本校验不匹配 | `mission.exe` 拒绝加载 DLL | 优先使用 VS2019 (`v142`) 编译；M0 第一步即检查 `UtPluginVersion` 匹配结果 |
| 默认行为树/自动射手干扰 | RL 控制与默认脚本双开火、机动冲突 | 1v1 模板完全自建，受控平台禁用所有自动作战处理器，C++ 侧接管全部指令 |
| 多进程并行端口/目录冲突 | 并发采样写串文件或监听失败 | `RunManager` 为每个 worker 动态分配独立端口与唯一 `run_dir`；异常退出自动强杀残留进程 |
| C++ 同步阻塞导致训练吞吐低 | 样本采样慢 | 训练模式关闭 `.evt` / `.aer` 与态势推流，采用 `-es` 全速 + `SubprocVecEnv` 多核并发；若 TCP RTT 超预算，通过 `ITransport` 切换为 Windows 共享内存（`CreateFileMapping`），必要时 M2 后切 MsgPack |
| 跨语言特征口径不一致 | 换 Java/Python/Cesium 后端后策略退化 | 强制共用 `protocol/obs_action_spec.json` 与 `model_bundle/`，M2/M3 设数值一致性硬门禁 |
| Sim-to-Sim 参数漂移 | 修改平台/武器参数后旧模型失效 | 模型 `metadata.json` 绑定引擎与场景模板版本号，底层物理参数变更必须重新评估或微调 |
| 误改上游 `AfsimLangGraph/` | 污染其他项目正在维护的仓库，破坏其施工纪律与提交历史 | 该目录在本项目中**只读**：禁止新增/修改/删除文件，禁止在其仓库提交；只允许读源码与文档作借鉴，M4 适配器只读其产物 |

### 10.3 合规红线（不可突破）

1. **受控技术信息保护**：`afsim2.9en/`、`zip/`、自研 C++ 插件（含 AFSIM 头文件引用）、场景文件、仿真轨迹与衍生训练模型**严禁**上传公共 GitHub/Gitee、公共网盘或公有云服务。
2. **禁止受限通道与受限脚本**：不使用标注 `CUI//REL TO USA ONLY` 的 UCI/ActiveMQ 方案作为主通道，不直接将官方 `demos/air_to_air/` 带受限声明的脚本作为产品资产分发。
3. **对外展示脱敏**：任何对外演示仅允许使用经批准的脱敏可视化效果与聚合指标报告。

### 10.4 提交与推送约定

1. **默认提交并推送**：每个可验收的变更（代码 + 测试 + 文档齐全）完成后，直接 `git commit` 并 `git push origin main`，不再逐次询问。
2. **提交信息**：中文；首行 `AFSIMRL: <阶段或内容摘要>`，正文分条列出交付、验收证据与已知限制。
3. **提交范围**：只提交自研文件。官方 demo 原件、射表等受控材料统一放在 `references/`（已在 `.gitignore` 中忽略），不得暂存。
4. **推送前自检**：确认远程仓库为私有；推送被拒或凭据异常时停下报告，不改写历史、不强制推送。
5. **提交前置条件**：测试未通过或验收门未达成时不得提交；修复并重新验证后再提交。

---

**文档结束（v2.0）**
