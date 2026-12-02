# V3-M0a 运动仲裁接口规范

本规范冻结 V3-M0a Spike 1 的运动控制权、指令序号、回执和恢复语义，作为 V3-M0b 正式仲裁器的输入。机器可读枚举和不变量见 [`protocol/m0a_motion_arbitration_spec.json`](../protocol/m0a_motion_arbitration_spec.json)。本规范不实现 bridge v2，也不修改现有 V2 行为。

## 1. 边界与职责

托管单位的所有 mover 改写必须经过唯一仲裁入口：

```text
IssueMotion(unit, command, owner, command_seq) -> MotionReceipt
```

- bridge 负责批量命令去重、单位与目标引用检查，并把单元命令交给仲裁器；
- 仲裁器负责序号、控制权、抢占、回执和生命周期事件；
- 脚本技能执行器负责把已授权技能转成 `GoToLocation`、`FollowRoute`、`ReturnToRoute` 等 AFSIM 原生命令；
- 除仲裁器授权的技能执行器外，托管单位不得挂载会重申 route 或改写 mover 的处理器。

静态 route 是路线声明和恢复目标，不是第二个并行控制源。

## 2. 指令包络

每个订单至少包含：

| 字段 | 约束 | 语义 |
|---|---|---|
| `unit_id` | episode 内稳定且唯一 | 被控制单位 |
| `command_seq` | 每单位、每 episode 从 1 开始严格递增的正 `int32` | 幂等关联与过期拒绝依据 |
| `owner` | `NATIVE`、`RL_COMMAND`、`SKILL_INTERNAL` | 本次控制权来源 |
| `skill_id` | 必须存在于当前 `skill_catalog_hash` | 要启动或保持的技能 |
| `target_track_id` / `zone_id` | 按技能目标类型二选一或均为空 | 航迹或区域引用 |
| `parameters` | 只允许技能目录声明的有限参数 | 禁止任意脚本或底层控制注入 |

同一批 ACT 中一个单位最多出现一次；重复项在进入单元仲裁前以 `REJECTED / DUPLICATE_UNIT_ORDER` 拒绝。未出现的单位等价于 `KEEP`。显式 `KEEP` 会消费新的 `command_seq` 并返回回执，但不得改变 `active_command_seq`、技能计时或当前运动。

新收到的序号无论最终接受还是拒绝都会被消费。后续 `command_seq <= last_processed_seq` 均为 `STALE_SEQUENCE`。这条规则禁止用同一序号替换曾被拒绝的载荷，使重放结果保持确定。

## 3. 控制权、状态与回执

控制权：

| 名称 | 值 | 含义 |
|---|---:|---|
| `NATIVE` | 0 | 未托管或安全回退使用的 AFSIM 原生控制 |
| `RL_COMMAND` | 1 | 联合指挥官下达的技能意图 |
| `SKILL_INTERNAL` | 2 | 已获授权技能内部的连续控制 |

技能状态：`IDLE(0)`、`RUNNING(1)`、`DONE(2)`、`FAILED(3)`、`INTERRUPTED(4)`。

每条指令必须产生一条 `MotionReceipt`：

| 字段 | 说明 |
|---|---|
| `command_seq` | 本回执对应的请求序号 |
| `result` | `ACCEPTED(1)`、`INTERRUPTED_PREVIOUS(2)` 或 `REJECTED(3)` |
| `reason` | 稳定错误码；成功时必须为 `NONE(0)` |
| `skill_state` | 处理请求后的当前状态 |
| `control_owner` | 处理请求后的控制权持有者 |
| `active_command_seq` | 当前真正控制运动的已接受指令；拒绝时保持原值 |

`INTERRUPTED_PREVIOUS` 是成功结果：新指令已进入 `RUNNING`，同时必须为旧 `active_command_seq` 产生独立的 `INTERRUPTED / PREEMPTED_BY_NEW_COMMAND` 生命周期事件。回执只回答“这条请求是否生效”，`DONE`、`FAILED` 和后续 `INTERRUPTED` 属于独立事件流，不能伪装成第二条命令回执。

## 4. 校验与原子性

单元请求按以下顺序处理：

1. 校验包络、单位存活、序号和 owner；
2. 校验技能是否适用于单位类型；
3. 校验目标类型、引用、通视、资源、地形能力和安全约束；
4. 记录 `last_processed_seq`；
5. 调用技能执行器；
6. 成功后原子更新 `active_command_seq`、owner、技能状态和计时；
7. 发布回执；发生抢占时另发旧技能生命周期事件。

任一校验失败都必须满足“不改运动、不改活动技能、不改 owner、不重置计时”。原生执行调用返回失败时使用 `REJECTED / EXECUTION_FAILED`；M0b 实现必须在调用前完成可判定校验，并在无法保证旧运动不变时进入确定性安全回退，同时显式产生 `FAILED` 事件，禁止静默继续。

AuxData 交接采用“载荷先写、序号后写”的提交标记：请求侧最后写 `command_seq`，回执侧最后写对应序号。读取方看到新序号后读取载荷，并再次确认序号未变化。AuxData 只保存最新交接状态；可追溯事件由 bridge 日志和协议事件数组保存。

## 5. 拒绝原因

稳定原因码分为四组：

- 顺序与格式：`STALE_SEQUENCE`、`MALFORMED_REQUEST`、`DUPLICATE_UNIT_ORDER`；
- 单位与技能：`UNIT_NOT_FOUND`、`UNIT_DEAD`、`UNKNOWN_SKILL`、`SKILL_NOT_ALLOWED`、`OWNER_CONFLICT`；
- 目标与环境：`TARGET_REQUIRED`、`TARGET_FORBIDDEN`、`TARGET_NOT_FOUND`、`TARGET_TYPE_MISMATCH`、`ZONE_NOT_FOUND`、`LOS_BLOCKED`、`TERRAIN_UNAVAILABLE`；
- 执行与安全：`RESOURCE_UNAVAILABLE`、`SAFETY_BLOCKED`、`EXECUTION_FAILED`。

完整数值映射由机器可读规范唯一维护。新增原因只能追加，不能复用或改变已有数值；任何变更都必须升级 `spec_version`。

## 6. 路线恢复规则

真引擎实测表明，命令返回成功只代表当次调用被接受，不能证明控制权持续有效。活动 route 点数和 `IsExtrapolating()` 必须同时纳入状态与日志。

- `GoToLocation` 会把活动路线替换为单点路线；
- `ReturnToRoute` 或显式 `FollowRoute("DEFAULT_ROUTE")` 可恢复声明路线；
- 默认 `GoToSpeed` 和 `TurnToHeading` 可能进入外推，恢复时必须显式返回路线；
- 保留路线的停留恢复可保持位置连续；直接提前解除停留会把停留时间计入旧路径时钟，已实测出现位置跳变，因此不得作为正式恢复实现；
- 被拒绝指令不得调用 mover，活动路线和外推状态必须与拒绝前一致。

## 7. M0a 真引擎验收

隔离场景由 C++ 探针向一个有 mover 的无武装地面单位下发四条请求：

| 请求 | 预期回执 | 运动证据 |
|---|---|---|
| `seq=1, DIVERT_LOCATION` | `ACCEPTED / NONE` | 活动 route 从 3 点变为 1 点 |
| `seq=2, RETURN_DEFAULT_ROUTE` | `INTERRUPTED_PREVIOUS / NONE` | 旧 `seq=1` 产生 `INTERRUPTED`，route 恢复 3 点 |
| `seq=1, DIVERT_LOCATION` | `REJECTED / STALE_SEQUENCE` | `active_command_seq` 保持 2，route 保持 3 点 |
| `seq=3, UNKNOWN` | `REJECTED / UNKNOWN_SKILL` | `active_command_seq` 保持 2，route 保持 3 点 |

复现命令：

```powershell
cmake --build workspace/v3_m0a/auxdata-probe-build --config Release
.\.venv\Scripts\python.exe -m tools.v3_m0a_auxdata_probe --motion-contract
```

两次 AFSIM 2.9 运行的请求、脚本回执、C++ 读取回执、生命周期事件和路线采样完全一致，摘要位于 `workspace/v3_m0a/auxdata-probe-runs/auxdata-irc07xwp/` 与 `auxdata-ovsgj_db/`。含本合约的最终快速回归摘要位于 `workspace/v3_m0a/regression/quick-iwx8zcw8/summary.json`。提交 `e570fdf` 的 16 文件 Git 快照在仓库外重新构建后，27 次真引擎快速回归同样通过；摘要位于 `workspace/v3_m0a/isolated-regression/one-shot-ea2d31b5/isolation-summary.json`。

## 8. 冻结结论与 M0b 输入

Spike 1 的控制权、序号、回执、拒绝不变式和路线恢复规则据此定型。M0b 可以实现正式仲裁器，但仍需补齐：

1. 将机器可读错误码接入 bridge v2 JSON 回执；
2. 为最终技能目录逐项绑定目标类型和参数 schema；
3. 对安全回退、技能 `DONE/FAILED` 和进程异常进行故障注入；
4. 用多单位批量 ACT 验证重复单位、部分拒绝和逐单位原子性。
