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
{"type":"HELLO","protocol_version":1,"spec_version":1,"afsim_version":"2.9.0",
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
- `events` 为本步新增的原子事件字符串，当前包含 `RADAR`、`FIRE`、`WEAPON_HIT`、`WEAPON_MISSED`、`OWN_KILLED`、`ENEMY_KILLED`、`CRASHED`、`OUT_OF_BOUNDS`，格式为 `时间|类型|详情`。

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
