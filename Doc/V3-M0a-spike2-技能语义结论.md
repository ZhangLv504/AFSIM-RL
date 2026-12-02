# V3-M0a Spike 2 技能语义结论

当前完成的是 Spike 2 的第一层微场景验收：在同一自包含场景中验证 `ADVANCE_COVER`、`EVADE_NOTCH`、`SEARCH_ACTIVE` 和 `EMCON_SILENT` 四个脚本技能确实改变 AFSIM 的 mover、传感器和航迹状态。完整联合编成及“坦克先突击 / 先 SEAD 后推进”A/B 结局对照尚未完成，因此 Spike 2 仍是部分覆盖。

## 场景与方法

场景模板为 [`m0a_skill_semantics.txt`](../scenarios/joint_air_ground/m0a_skill_semantics.txt)，运行器为 [`v3_m0a_skill_semantics.py`](../tools/v3_m0a_skill_semantics.py)。运行器在独立目录渲染两种配置：

- `dted`：加载本机 `afsim2.9en/demos/coverage_demos/dted/w107/n39.dt2`，覆盖 N39/W107 科罗拉多区域；
- `flat`：不配置 terrain，作为相同平台、路线和技能时序的平地对照。

微场景包含一个蓝方地面单位、一个蓝方飞机和一个红方防空传感器站。技能均由 `WSF_STATE_MACHINE` 的状态进入动作触发，场景中没有第二个 mover 或传感器控制源。

## 真引擎结果

| 技能 | 真引擎动作 | 验收观测 |
|---|---|---|
| `ADVANCE_COVER` | `FollowRoute("M0A_ADVANCE_COVER_ROUTE")` | 活动 route 为 3 点；8 秒采样较初始移动约 `0.0001°`，速度非零；DTED 组保持 `height_agl=0`。 |
| `EVADE_NOTCH` | `TurnToHeading(90°)` | 航向由约 `0°` 变为 `90.0059°`。 |
| `EMCON_SILENT` | 关闭 `search` 传感器 | 初始和再次进入静默后的采样均为 `sensor_on=0`。重复进入静默按目标状态判定，具备幂等语义。 |
| `SEARCH_ACTIVE` | 开启 `search` 传感器 | `sensor_on=1`，并建立 1 条活动航迹。 |

DTED 组两个地形采样点分别为 `2766 m` 和 `3126 m`；平地组同点均为 `0 m`，证明两组没有误用相同地形配置。四个技能的进入记录均返回成功，验收同时检查物理状态而非只检查脚本分支日志。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_skill_semantics --repeat 10
.\.venv\Scripts\python.exe -m tools.v3_m0a_skill_semantics --flat --repeat 10
```

场景、引擎或地形位于其他目录时，可分别使用 `--scenario`、`--mission` 和 `--dted-dir` 指定绝对路径。

DTED 与平地各运行 10 次，共 20 次 AFSIM 2.9 仿真。每组的结构化记录和顺序在 10 次中完全一致，全部检查通过。摘要分别位于：

- `workspace/v3_m0a/skill-semantics/dted-g0ua6u2e/summary.json`
- `workspace/v3_m0a/skill-semantics/flat-pb7soj6c/summary.json`

提交 `7fffa44` 的四个必要文件已导出到仓库外临时目录，在清空进程 `PYTHONPATH` 和 `PYTHONHOME` 后使用本机引擎与 DTED 复验。DTED/平地各 10 次全部通过且组内记录一致：

```powershell
.\tools\run_v3_m0a_isolated_skill_semantics.ps1 -Revision 7fffa44
```

独立复验摘要位于 `workspace/v3_m0a/isolated-skill-semantics/snapshot-1fb1d15e/isolation-summary.json`，两组原始汇总与日志保存在同一目录。

本轮轻量场景的进程总耗时中位数约为 DTED `0.239 s`、平地 `0.208 s`。这些数字只用于确认工具能记录差异，不能替代 Spike 3 的完整联合负载吞吐验收。

## 能力边界

本轮 `SEARCH_ACTIVE` 使用确定性的 `WSF_GEOMETRIC_SENSOR` 隔离“技能开关—传感器工作—航迹建立”语义。它不产生真实电磁辐射，不能证明 ESM 发现、SEAD 压制或防空交战结果。因此当前结论是四个技能原语具有可观测执行语义，不是“先 SEAD 后推进”已经优于“坦克先突击”。

## 剩余验收

Spike 2 要转为通过，还需完成：

1. 建立 `2 蓝机 + 2 蓝坦 vs 1 红防空 + 2 红坦` 联合基准；
2. 将防空搜索替换为真实 `WSF_RADAR_SENSOR`，使静默/搜索影响 ESM 与 SEAD 窗口；
3. 实现固定剧本 A“坦克先突击”和 B“先 SEAD 后推进”；
4. 同种子各运行 10 局，比较结局分布、关键事件时序和单位存活时间；
5. 验证 0 抢控冲突、0 崩溃，并给出技能脚本化/C++ 分工清单。

在上述证据完成前，项目继续停留在 M0a。
