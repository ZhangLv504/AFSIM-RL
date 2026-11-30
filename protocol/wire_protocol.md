# 控制通道线协议 v1（M1.1 实现）

## 1. 传输与成帧

- 传输：本地 TCP，插件为**客户端**，Python 侧监听（`RunManager` 为每个 worker 分配空闲端口）。
- 端口来源：场景 `rl_bridge` 块 `port <n>` 或环境变量 `WSF_RL_PORT`（后者优先）。
- 成帧：`[4 字节 uint32 大端长度][UTF-8 JSON]`，单帧上限 16 MB。
- Socket：`TCP_NODELAY` 开启；收发超时 10 s（超时视为链路故障，插件主动 `RequestTermination()`）。
- 编码：JSON 为扁平对象；数值统一 6 位小数；`-0.000000` 归一化为 `0.0`。

## 2. 时序

```text
Plugin                                   Python
  |-------- HELLO ----------------------->|
  |<------- HELLO_ACK --------------------|
  |                                       |
  |-------- OBS (step 1) ---------------->|
  |<------- ACT (STEP, action[15]) -------|
  |            ... 循环 ...               |
  |-------- OBS (step N, done=true) ----->|
  |<------- ACT (TERMINATE) --------------|
  |  仿真终止（exit code 0）               |
```

每步在 `RlStepEvent` 内**同步阻塞**等待 ACT，因此单步耗时为"仿真推进 + 一次 TCP 往返"。

## 3. 消息

### 3.1 HELLO（Plugin → Python）

```json
{"type":"HELLO","protocol_version":1,"spec_version":4,"afsim_version":"2.9.0",
 "step_interval":1.0,"controlled_platform":"BLUE1","target_platform":"RED1",
 "obs_dim":36,"action_dim":15}
```

### 3.2 HELLO_ACK（Python → Plugin）

```json
{"type":"HELLO_ACK","ok":true}
```

`type` 不含 `HELLO_ACK` 即视为握手失败，插件关闭连接并终止仿真。

### 3.3 OBS（Plugin → Python）

```json
{"type":"OBS","step_idx":7,"sim_time":7.0,"done":false,"done_reason":"",
 "obs":[36 个 float],"action_mask":[15 个 0/1],"events":[]}
```

- `obs` / `action_mask` 语义见 `protocol/obs_action_spec.json`；
- `done_reason` 当前由引擎产生 `max_steps`；Python 环境将 IPC 超时/断连映射为 `truncated=True` 和 `info["error"]`；
- `events` 为本步新增的原子事件字符串，当前包含 `RADAR`、`FIRE`、`WEAPON_PRESSURE`、`WEAPON_HIT`、`WEAPON_MISSED`、`OWN_KILLED`、`ENEMY_KILLED`、`CRASHED`、`OUT_OF_BOUNDS`，格式为 `时间|类型|详情`。

### 3.4 ACT（Python → Plugin）

```json
{"type":"ACT","step_idx":7,"cmd":"STEP","action":[0,0,1,0,0, 0,1,0, 0,1,0, 0,1, 1,0]}
```

- `cmd`：`STEP` 或 `TERMINATE`；
- `action`：15 维 0/1，每个分支恰好一个 1（见 spec）；
- `step_idx` 必须与当前 `OBS.step_idx` 完全一致；不一致时插件终止控制链路。

### 3.5 ERR（双向，预留）

```json
{"type":"ERR","code":1001,"msg":"..."}
```

## 4. 错误与鲁棒性

| 情况 | 插件行为 |
|---|---|
| 连接失败 | 打印错误 → `RequestTermination()`，退出码非 0 由应用决定 |
| 握手响应异常 | 关闭连接 + 终止仿真 |
| 单步收发超时（10 s） | 关闭连接 + 终止仿真 |
| 动作不是 15 维或任一分支不是 one-hot | 记录错误并终止控制链路 |
| `step_idx` 错位或未知 `cmd` | 记录错误并终止控制链路 |
| 动作选中被掩码项 | Python Gym 环境投影到该分支安全档；其他客户端若仍发送，C++ 侧拒绝 |

## 5. 版本与兼容

- `protocol_version` 变更 = 帧格式/握手语义变化；
- `spec_version` 变更 = 观测/动作维度或语义变化（必须同步 `obs_action_spec.json`）；
- Python 侧启动时应校验 `HELLO.spec_version` 与本地 spec 一致，不一致直接拒绝。

### 5.1 spec v3：丢锁后的 10 秒航迹记忆

v2 中 `track_has=0` 时索引 14–23 全为零；v3 起改为：

- `14 track_has` 仍为 0 —— 记忆不是真实航迹，**不参与发射合法性判定**；
- `15–22` 由最后一条有效航迹按匀速外推得到：位置外推用「数据停更时长」（`sim_time - GetUpdateTime()`），因为引擎会把失探航迹保留一段时间；方位/接近率用外推后的绝对位置相对**当前**本机位置与航向重算，不复用旧相对角；
- `23 track_age_norm` 表示**记忆龄期**（距最后一次看到该航迹对象的时长 / 10 s）；超过 10 s 记忆失效，15–23 归零；
- 记忆只覆盖最近 10 s；真实航迹一旦恢复，`track_has` 立即回到 1，记忆被真实值覆盖。

引擎侧不会把记忆伪装成真实航迹：动作掩码的 `fire_1` 仍要求真实 `trackPtr != nullptr`。

### 5.2 spec v4：发射包线掩码与有效压迫事件

- **发射掩码收紧**：`fire_one(14)` 除要求存在真实航迹、余弹与在飞弹数未达上限外，还要求目标航迹新鲜（`sim_time - GetUpdateTime() <= 2 s`）、距离 `<= fire_max_range`（默认 `60 km`）、且目标离轴角 `|ATA| <= fire_max_off_boresight`（默认 `60°`），防止对过时航迹或包线外目标盲射占槽；
- **边界盾方向锁存**：进入 30 km 安全带且继续向外飞时锁存初次选定的 ±45° 极端回转方向直至航向转回战场内部，避免因 `WSF_AIR_MOVER` 1 步滞后而在边界附近左右震荡越界；
- **有效压迫原子事件**：新增 `WEAPON_PRESSURE`（格式 `<time>|WEAPON_PRESSURE|<missile>-><target>`）。当我方在飞导弹以正接近率首次进入目标三维压迫半径 `weapon_pressure_range`（默认 `8 km`）时触发，且每发导弹至多记录一次，防止刷分。
