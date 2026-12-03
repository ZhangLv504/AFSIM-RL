# V3-M0a 无武装仿真阶段交接

当前处于 V3-M0a 前置验证阶段。Spike 1 运动仲裁接口已经定型；Spike 2 的四技能微场景已通过，但完整联合 A/B 剧本尚未验收；Spike 3 仍有出口缺口。 [运动仲裁接口规范](V3-M0a-运动仲裁接口规范.md) · [Spike 2 技能语义结论](V3-M0a-spike2-技能语义结论.md) · [M0a 出口条件核对](#m0a-出口条件核对)

## 已验收结果

| 检查 | 结果 | 仓库证据 |
|---|---|---|
| 路线覆盖与恢复 | 观察到返回成功的运动命令可被后续脚本覆盖。三个恢复工况均回到默认路线。 | [运动指令观测](V3-M0a-spike1-运动仲裁结论.md#观测结果) · `e7bb4bd` |
| 同种子重复运行 | 20 次均通过，每次的 65 条结构化记录一致。 | [重复运行基准](V3-M0a-spike1-运动仲裁结论.md#20-次重复运行基准) · `fc61b15` |
| 载具规模 | 6、24、96 辆各运行 20 次，共 60 次通过。每组的两条采样记录在复跑中一致。 | [载具规模基准](V3-M0a-spike1-运动仲裁结论.md#固定路线场景的载具规模基准) · `08e6716` |
| 并行吞吐 | 1、2、4 个并发进程共运行 216 次，采样均与串行基准一致。4 进程在本机测得 14.23 次/秒，为串行的 3.29 倍。 | [并行吞吐基准](V3-M0a-spike1-运动仲裁结论.md#96-辆载具场景的并行吞吐) · `8a6afb9` |
| 一键回归 | 默认快速模式 24 次、含 C++ 探针与运动仲裁合约的快速模式 27 次、完整模式 300 次均通过。当前 54 项单元测试通过。 | [快速回归中的行为检查](#快速回归中的行为检查) · `01b086b` |

规模与吞吐数字适用于本机、固定种子、固定路线、40 秒仿真及无武装载具场景。规模基准分别记录进程总耗时和仿真执行耗时。

## 接手复验

在项目根目录使用本地 Python 环境执行快速复验。完整模式用于重跑原验收样本量。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_mobility_regression
.\.venv\Scripts\python.exe -m tools.v3_m0a_mobility_regression --profile full
.\.venv\Scripts\python.exe -m pytest -q
```

默认从 `afsim2.9en/bin/mission.exe` 启动 AFSIM。引擎位于其他目录时，用 `--mission` 指定本地可执行文件。复跑单元测试需先准备[基础测试依赖](../requirements-m1.txt)。场景、探针和本页随 Git 提交，本地 Python 环境和引擎安装需另行准备，运行产物由复验命令生成。

1. 打开命令末尾打印的 `summary.json` 路径，检查 `passed` 和两项 `cross_checks`。
2. 若检查失败，按摘要中的 `report`、`log` 和 `failure_location` 找到对应报告、运行编号或批内编号。
3. 复验所得报告保存在 `workspace/v3_m0a/regression/` 的独立运行目录。交接时保留摘要和对应日志，以便核对当次数据。

## 独立目录复验

从提交 `2cce8ac` 导出六个受 Git 跟踪的文件到仓库外的临时目录。范围为 `tools/__init__.py`、四个 M0a 回归与探针模块，以及 `scenarios/joint_air_ground/m0a_spike1_motion_arbitration.txt`。快照仅包含这些文件。Python 与 AFSIM 仍使用本机安装，通过绝对路径启动。

在快照目录清除进程的 `PYTHONPATH` 和 `PYTHONHOME`，确认 `tools` 从快照导入。每次复验将变量设为 Python、引擎和新报告目录的绝对路径。

```powershell
& $pythonPath -s -m tools.v3_m0a_mobility_regression --profile quick --mission $missionPath --out-dir $reportPath
& $pythonPath -s -m tools.v3_m0a_mobility_regression --profile full --mission $missionPath --out-dir $reportPath
```

快速模式共启动引擎 21 次，四项检查和两组跨报告对照均通过。路线、重复运行、三组载具规模以及并行测试的串行基准，其采样均与开发工作区的快速报告一致。本机摘要保存在 `workspace/v3_m0a/isolated-regression/2cce8ac-fff952fb/quick-01lc68kn/summary.json`。

完整模式从提交 `8e51feb` 导出相同的六个文件。与快速复验使用的提交相比，这些文件内容一致。297 次引擎启动全部通过，其中路线覆盖与恢复 1 次、同种子复跑 20 次、载具规模 60 次、并行测试 216 次。四项检查和两组跨报告对照均通过。

逐项对照开发工作区的完整基准 `workspace/v3_m0a/regression/full-6dgne213/`。单次、复跑、三种载具规模和并行测试串行基准的六组采样均一致。本次独立摘要和日志位于 `workspace/v3_m0a/isolated-regression/8e51feb-3496d152/full-mriy03dl/`。

## 无武装只读回执接口核查

本机 AFSIM 2.9 源码显示，平台脚本可通过 `SetAuxData` 写入整数诊断标记，C++ 可在同一平台上通过 `GetAuxDataConst()` 读取。后者返回只读引用且不触发辅助数据访问通知。[平台脚本绑定](../afsim2.9en/swdev/src/core/wsf/source/script/WsfScriptPlatformClass.cpp) · [脚本的写入实现](../afsim2.9en/swdev/src/core/wsf/source/script/WsfScriptAuxDataUtil.hpp) · [C++ 的只读实现](../afsim2.9en/swdev/src/core/wsf/source/WsfAuxDataEnabled.cpp)

写入实现先取得可写容器，再赋值。容器访问通知发生在赋值之前，因此以计划采样时实际读到的值作为通过证据。先检查属性是否存在，再按整数类型读取，分别报告属性缺失与类型不符。底层按实际类型匹配，字符串 `"1"` 不会当作整数 `1` 读出。[容器的属性检查](../afsim2.9en/swdev/src/tools/util/source/UtAttributeContainer.hpp) · [按类型读取的实现](../afsim2.9en/swdev/src/tools/util/source/UtAttributeBase.hpp)

### 只读探针验收条件

使用一个无武装平台。脚本在不同仿真时刻发布固定标记，C++ 在单独安排的采样时刻读取并输出诊断日志。每条记录包含工况、平台名、仿真时刻、读取状态，以及成功读取时的整数序号。

| 工况 | 通过条件 |
|---|---|
| 正常发布 | 依序读到整数标记 `1` 和 `2`，两条记录的 C++ 读取时刻均晚于对应的脚本发布时刻。 |
| 属性缺失 | 记录缺失状态，本次采样没有有效整数序号。 |
| 类型不符 | 独立工况从一开始发布字符串标记。C++ 记录类型不符，本次采样没有有效整数序号。 |

### 只读探针实测

在两个单平台无武装场景中运行独立诊断插件。正常场景在仿真时刻 1 和 2 秒写入整数，C++ 在 1.5 和 2.5 秒依序读到 1 和 2。两个场景在 0.5 秒均记录 `missing`。字符串场景在 1.5 和 2.5 秒均记录 `wrong_type`，没有整数序号。两次复跑的脚本发布记录和 C++ 采样记录完全一致。

在项目根目录配置并构建与本机 AFSIM 2.9 Release x64 SDK 匹配的独立探针，再运行校验。构建读取 SDK 的异常处理选项，当前引擎要求 `release-hwe`。

```powershell
cmake -S cpp_plugin/auxdata_probe -B workspace/v3_m0a/auxdata-probe-build -G "Visual Studio 16 2019" -A x64
cmake --build workspace/v3_m0a/auxdata-probe-build --config Release
.\.venv\Scripts\python.exe -m tools.v3_m0a_auxdata_probe
```

校验命令默认使用 SDK 构建目录下的 Release `mission.exe`，在独立目录加载诊断插件。日志和 `summary.json` 写入 `workspace/v3_m0a/auxdata-probe-runs/`。本次复跑记录位于 `auxdata-46gjqc_g` 和 `auxdata-0ov2e_ik`。原有无武装快速回归及 50 项项目单测均通过。

验收覆盖脚本发布到 C++ 只读采样这一方向。插件与脚本在同一平台上的双向交接见[无武装同平台双向往返实测](#无武装同平台双向往返实测)。

### 通过一键回归运行只读探针

构建 DLL 后，用以下命令加跑 C++ 探针。默认仍运行四项脚本检查，`summary.json` 在独立的 `auxdata_probe` 字段记录 `SKIPPED`、`PASS` 或 `FAIL`。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_mobility_regression --with-auxdata
```

`--auxdata-mission` 和 `--auxdata-plugin` 可指定匹配的 SDK 宿主及 DLL。启用后，详细报告为 `auxdata.json`，日志为 `auxdata.log`，两者与总摘要同目录。若 DLL 或宿主缺失，摘要记录 `failure_location` 和 `setup_error`，整次回归退出码为 2，四项脚本结果仍可单独查看。

快速模式已实测默认跳过、启用通过和缺失 DLL 报错三种状态。三次回归的四项脚本检查和两组对照均通过，51 项单元测试通过。

### 只读探针独立构建复验

从提交 `329d346` 导出 11 个文件到仓库外的临时目录。在前述六文件快照之外，加入只读探针的 Python 模块、CMake 工程及 C++ 源码、两个无武装辅助数据场景。使用本机已构建的 AFSIM 2.9 SDK 和 Visual Studio 2019 在新目录编译 Release DLL。

```powershell
cmake -S $probeSource -B $buildDir -G "Visual Studio 16 2019" -A x64 "-DAFSIM_ROOT=$sdkRoot"
cmake --build $buildDir --config Release
$probeDll = Join-Path $buildDir "Release/wsf_m0a_auxdata_probe.dll"
& $pythonPath -s -m tools.v3_m0a_mobility_regression --profile quick --mission $standardMission --with-auxdata --auxdata-mission $probeMission --auxdata-plugin $probeDll --out-dir $reportPath
```

在快照源码根目录运行。路径变量分别指向快照中的探针工程、新构建目录及报告目录，以及本机的 SDK、Python、脚本回归宿主和 SDK Release 宿主。MSBuild 对临时目录内的增量构建给出 `MSB8029` 警告，本次验证采用新目录全量构建。

快速回归共启动 23 次引擎，其中脚本检查 21 次、C++ 探针 2 次。四项脚本检查、两组跨报告对照和 C++ 探针全部通过。与开发工作区报告 `workspace/v3_m0a/regression/quick-pvlnzy5r/` 对照，六组脚本采样和四组 C++ 探针发布与读取记录均一致。

构建日志及本机验收报告位于 `workspace/v3_m0a/isolated-regression/329d346-auxdata-3f5e9dc6/`，其中 `quick-iignzm2p/summary.json` 为运行摘要。

### 一键执行独立构建与快速回归

在项目根目录用 PowerShell 7 执行。命令预设使用本地 Python 和已构建的 AFSIM 2.9 SDK，需要 Git、CMake 和 Visual Studio 2019。

```powershell
.\tools\run_v3_m0a_isolated_auxdata.ps1
.\tools\run_v3_m0a_isolated_auxdata.ps1 -Revision 329d346
```

默认导出 `HEAD`。基础快照包含 11 个文件，额外的无武装行为文件和运动仲裁合约场景按指定修订所含文件导出，当前完整快照共 16 个文件。用 `-Revision` 指定其他提交，或用 `-AfsimRoot`、`-PythonExe`、`-ReportRoot` 指定本地路径。每次运行创建新的证据目录，`isolation-summary.json` 记录源提交、构建产物路径、各阶段日志和回归摘要。失败时退出码为 2，并在 `failed_step` 记录发生问题的阶段。

命令已从提交 `df56de6` 完成独立构建，快速回归的 23 次仿真全通过。缺少 SDK 及旧提交缺少所需源码的工况分别定位到 `dependencies` 和 `snapshot`。通过验收的运行摘要位于 `workspace/v3_m0a/isolated-regression/one-shot-037e4ba7/isolation-summary.json`。本机的 Windows PowerShell 执行策略禁止运行脚本，以上验收使用 PowerShell 7。

提交 `e570fdf` 的 16 文件 Git 快照也已在仓库外重新配置并构建 DLL。快速回归的 27 次真引擎运行全部通过，其中运动仲裁合约的请求、双端回执、生命周期事件和路线采样与开发工作区一致。摘要位于 `workspace/v3_m0a/isolated-regression/one-shot-ea2d31b5/isolation-summary.json`。

## 无武装固定标记回显实测

在独立诊断插件中增加单平台回显场景。C++ 只在指定的回显平台上发布两个固定整数，脚本读取后记录仿真时刻、状态和序号。场景中的平台只用于承载诊断数据。

脚本于 0.5 秒确认标记缺失。C++ 分别在 1 秒和 2 秒发布整数 `1`、`2`，脚本于 1.5 秒和 2.5 秒分别回显对应值。两次运行的发布和采样记录完全一致。原有两个只读用例、无武装快速回归与 51 项单元测试均通过。

用当前 SDK 构建目录重新编译探针，然后单独运行回显用例。

```powershell
cmake --build workspace/v3_m0a/auxdata-probe-build --config Release
.\.venv\Scripts\python.exe -m tools.v3_m0a_auxdata_probe --echo
```

两次实测的日志和摘要位于 `workspace/v3_m0a/auxdata-probe-runs/` 下的 `auxdata-l94eokfr` 和 `auxdata-rrf48lq2`。

## 无武装同平台双向往返实测

在一个无 mover 的被动平台上完成 C++ 与脚本的两轮请求—响应。C++ 分别在仿真时刻 1 秒和 2 秒写入整数 `1`、`2`；脚本在 1.25 秒和 2.25 秒读到请求后写回 `11`、`12`；C++ 在 1.5 秒和 2.5 秒依序读到回复。脚本在 0.25 秒、C++ 在 0.5 秒均先确认各自读取的属性尚不存在。

验收器同时核对平台名、来源、仿真时刻、状态、序号与记录顺序。两次运行均通过，4 条写记录和 6 条读记录完全一致。原有脚本到 C++ 只读用例及 C++ 到脚本固定回显用例也复跑通过。包含 C++ 只读探针的快速回归及 52 项项目单测通过。

```powershell
cmake --build workspace/v3_m0a/auxdata-probe-build --config Release
.\.venv\Scripts\python.exe -m tools.v3_m0a_auxdata_probe --roundtrip
```

两次往返摘要位于 `workspace/v3_m0a/auxdata-probe-runs/` 下的 `auxdata-ljsiqmcy` 和 `auxdata-yvkem4q5`，快速回归摘要位于 `workspace/v3_m0a/regression/quick-cg0igy4z/summary.json`。该实测证明同一平台内双向传值与请求—响应时序可行；正式技能命令的数据结构、确认状态和错误语义仍需在接口定版时确定。

## 无武装运动仲裁合约实测

在有 mover 的单个无武装地面单位上，由独立 C++ 探针按提交标记下发四条业务指令，脚本技能执行器处理后写回结构化回执，C++ 再读取相同回执。接口及稳定枚举已冻结在[运动仲裁接口规范](V3-M0a-运动仲裁接口规范.md)和 [`m0a_motion_arbitration_spec.json`](../protocol/m0a_motion_arbitration_spec.json)。

| 请求 | 回执 | 活动运动状态 |
|---|---|---|
| `seq=1` 改道 | `ACCEPTED` | route 从 3 点变为 1 点 |
| `seq=2` 恢复默认路线 | `INTERRUPTED_PREVIOUS` | 旧 `seq=1` 显式进入 `INTERRUPTED`，route 恢复 3 点 |
| 过期 `seq=1` 改道 | `REJECTED / STALE_SEQUENCE` | `active_seq=2`，route 保持 3 点 |
| `seq=3` 未知技能 | `REJECTED / UNKNOWN_SKILL` | `active_seq=2`，route 保持 3 点 |

两次 AFSIM 2.9 运行的 4 条请求、8 条脚本/C++ 回执、1 条抢占生命周期事件及 5 条路线采样完全一致。复现命令：

```powershell
cmake --build workspace/v3_m0a/auxdata-probe-build --config Release
.\.venv\Scripts\python.exe -m tools.v3_m0a_auxdata_probe --motion-contract
```

摘要位于 `workspace/v3_m0a/auxdata-probe-runs/` 下的 `auxdata-irc07xwp` 和 `auxdata-ovsgj_db`，含本合约的最终快速回归摘要为 `workspace/v3_m0a/regression/quick-iwx8zcw8/summary.json`。拒绝请求均未改写活动路线、owner 或活动指令序号，证明回执不只反映脚本分支，还与真实 mover 状态一致。

## 无武装路线冲突对照

两辆无武装地面载具使用结构相同的默认路线，并在同一时间接收请求。一个场景脚本发起向东改道，另一个场景脚本请求恢复默认路线。受保护组在改道窗口内拦截恢复请求，允许覆盖组直接执行。

| 仿真时间 | 允许覆盖组 | 受保护组 |
|---|---|---|
| 10–11 秒 | 接受改道，活动路线为 1 个航点，向东移动。 | 接受改道，活动路线为 1 个航点，向东移动。 |
| 12–18 秒 | 接受恢复请求，切回 3 个航点的默认路线。18 秒的东向经度偏移比 11 秒小。 | 拦截恢复请求，继续沿 1 个航点的路线向东。18 秒的东向经度偏移增至约 0.001831°，允许覆盖组为约 0.000195°。 |
| 20–24 秒 | 21 秒再次接受恢复请求，24 秒的活动路线为 3 个航点。 | 20 秒解除保护，21 秒接受恢复请求，24 秒切回 3 个航点的默认路线。 |

校验同时检查两个来源的处理日志、活动路线航点数和实际经度偏移。两次 AFSIM 2.9 运行全部通过，摘要完全一致。两个来源均由场景脚本模拟。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_route_conflict
```

两次实测的日志和摘要位于 `workspace/v3_m0a/route-conflict/` 下的 `conflict-fnajh04v` 和 `conflict-wb9wfbm6`。

### 改道请求被拒绝

同一场景加入第三辆无武装载具。第 10 秒请求跟随一个不存在的命名路线，引擎返回失败。第 9 秒和第 11 秒的活动路线均为原有 3 个航点，保护标记均为关闭。北向纬度偏移从 0.00162215° 增至 0.00198263°，经度偏移为 0，说明请求失败后载具仍沿原路线向北。

第 12 秒的默认路线更新被接受。第 18 秒保护标记仍为关闭，载具沿重新应用的路线朝起始航点返回。失败后的连续行驶以第 12 秒之前的采样为准。

使用同一复现命令运行两次，摘要完全一致，有效改道和保护解除的原有检查同时通过。扩展后的日志和摘要位于 `workspace/v3_m0a/route-conflict/` 下的 `conflict-x9w7tiov` 和 `conflict-2f0rv8up`。

## 无武装仿真的并发耗时与内存

使用 96 辆地面载具沿固定路线行驶的 40 秒场景。1、2、4 个并发进程各运行 3 批，每批完成 24 次仿真。216 次运行均通过，采样结果与原串行基准一致。

| 并发进程 | 每批总耗时中位数 | 每秒运行次数中位数 | 三批工作集采样峰值的最大值 |
|---:|---:|---:|---:|
| 1 | 4.840 s | 4.96 | 69.2 MiB |
| 2 | 2.598 s | 9.24 | 138.4 MiB |
| 4 | 1.418 s | 16.92 | 276.4 MiB |

在本机的这组负载下，4 进程的吞吐约为串行的 3.41 倍，采样峰值约为 4 倍。

采样线程以 10 ms 为目标间隔，对本批仍在运行的 `mission.exe` 的当前工作集求和。所有批次都采到了每个进程和设定的最大并发数。结果受采样间隔限制，共享页面可能在多个进程的工作集中重复计入。 [Windows 工作集计数器](https://learn.microsoft.com/en-us/windows/win32/api/psapi/ns-psapi-process_memory_counters)

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_mobility_parallel --measure-memory
```

默认报告为 `workspace/v3_m0a/mobility_parallel_memory.json`，记录各批总耗时、采样覆盖和峰值字节数。仿真失败或采样覆盖不足的批次从内存汇总中排除。短超时对照确认失败批次被排除，相关仿真进程已退出。

## 独立二维数值网格的读取与求和成本

使用 Python 3.12.7 和 NumPy 2.3.5 生成三个尺寸的合成 `float32` 网格。每次完整读取本地 `.npy` 文件，以 `float64` 累加并核对总和。每种尺寸先预热一次，再计时 20 次。另跑一次记录 Python 和 NumPy 在读取及求和期间的可追踪分配峰值。 [NumPy 内存管理](https://numpy.org/doc/stable/reference/c-api/data_memory.html) · [Python 内存追踪](https://docs.python.org/3/library/tracemalloc.html)

| 网格尺寸 | 数组数据量 | 读取中位数范围 | 求和中位数范围 | 追踪分配峰值 |
|---:|---:|---:|---:|---:|
| 256×256 | 0.25 MiB | 0.122–0.135 ms | 0.027–0.028 ms | 0.315 MiB |
| 1024×1024 | 4 MiB | 1.086–1.134 ms | 0.452–0.475 ms | 4.065 MiB |
| 4096×4096 | 64 MiB | 17.601–18.303 ms | 7.393–7.833 ms | 64.064 MiB |

区间取两轮运行的中位数。两轮均通过尺寸、数据类型及总和检查。最大网格的读取约占读取与求和中位数之和的七成，分配峰值接近整表数据量。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_grid_benchmark
.\.venv\Scripts\python.exe -m tools.v3_m0a_grid_benchmark --out workspace/v3_m0a/grid_benchmark_repeat.json
```

首轮报告为 `workspace/v3_m0a/grid_benchmark.json`。两份报告保留逐次耗时和分配峰值字节数。

### 整表与按 128 行分块的对照

两种方式读取同一份合成 `.npy` 文件，以 `float64` 累加并验证总和。分块方式用 `np.fromfile` 顺序读取，处理完当前块后释放数组。每种方式预热后各计时 20 次，交替交换先后顺序。端到端耗时包含文件读取、计算、校验和数组释放，分配峰值另行测量。 [NumPy 分块读取接口](https://numpy.org/doc/2.3/reference/generated/numpy.fromfile.html)

| 网格尺寸 | 整表耗时中位数范围 | 分块耗时中位数范围 | 整表分配峰值 | 分块分配峰值 |
|---:|---:|---:|---:|---:|
| 256×256 | 0.144–0.159 ms | 0.144–0.163 ms | 0.315 MiB | 0.198 MiB |
| 1024×1024 | 1.720–1.756 ms | 2.077–2.140 ms | 4.065 MiB | 0.573 MiB |
| 4096×4096 | 27.516–27.660 ms | 28.575–29.065 ms | 64.064 MiB | 2.073 MiB |

耗时区间取两轮的中位数，峰值取两轮较大值。4096×4096 网格的分配峰值减少约 96.8%，端到端耗时增加约 4%–5%。1024×1024 网格的耗时增加约 21%–22%。这些取舍对应本机、预热后的顺序读取和求和。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_grid_benchmark --chunk-rows 128
.\.venv\Scripts\python.exe -m tools.v3_m0a_grid_benchmark --chunk-rows 128 --out workspace/v3_m0a/grid_chunk_comparison_repeat.json
```

首轮报告为 `workspace/v3_m0a/grid_chunk_comparison.json`。两轮均通过总和校验。单行块、最后一块不足 128 行等尺寸边界通过，截断文件和错误总和均被拒绝。

## 无武装行为语义对照

两辆无武装地面载具沿相同的两航点路线以 20 m/s 行驶。第 10 秒先采样确认位置和速度一致，再让一辆沿原路线继续行驶，另一辆定时停留至第 30 秒。原对照观测至第 24 秒。停留通过速度和经纬度共同判定。

| 仿真时间 | 继续行驶速度 | 继续行驶纬度偏移 | 定点停留速度 | 定点停留纬度偏移 |
|---:|---:|---:|---:|---:|
| 10 秒，行为分流前 | 20 m/s | 0.00180239° | 20 m/s | 0.00180239° |
| 11 秒 | 20 m/s | 0.00198263° | 0 m/s | 0.00180239° |
| 18 秒 | 20 m/s | 0.00324430° | 0 m/s | 0.00180239° |
| 24 秒 | 20 m/s | 0.00432574° | 0 m/s | 0.00180239° |

两车在采样中保持两航点活动路线，均未进入外推状态。两次 AFSIM 2.9 运行的行为选择与状态记录完全一致。校验器能识别停留后位置漂移、速度异常和样本缺失。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_neutral_behavior
```

日志和摘要位于 `workspace/v3_m0a/neutral-behavior/` 下的 `behavior-q03at9z2` 和 `behavior-8ym1slt4`。

### 停留到期后的自动恢复

将同一场景延长至第 40 秒，第 30 秒的停留到期时间保持不变。第 29.9 秒停留组速度为 0 m/s，纬度偏移仍为停留开始时的 0.00180239°。第 30.1 秒速度恢复至 20 m/s，自停留点继续向北。

| 恢复组采样时间 | 继续组对应时间 | 两组纬度偏移 |
|---:|---:|---:|
| 30.1 秒 | 10.1 秒 | 0.00182041° |
| 31 秒 | 11 秒 | 0.00198263° |
| 38 秒 | 18 秒 | 0.00324430° |

按相同的累计行驶时间比较，三个采样点的经纬度均在 0.0000001° 的比较容差内，活动路线保持两个航点。继续及停留阶段的原有采样也通过复核。两次 AFSIM 2.9 摘要完全一致，校验器能识别提前恢复、恢复后速度偏差和位置跳变。

沿用上面的复现命令。到期恢复日志和摘要位于 `workspace/v3_m0a/neutral-behavior/` 下的 `behavior-z39m0ye9` 和 `behavior-sjcsm_lj`。

### 提前解除停留的连续性

独立对照加入第三辆无武装载具。它在第 10 秒开始停留，原定第 30 秒到期，第 20 秒调用 `Unpause()` 提前解除。继续组用来比较相同累计行驶时间的位置。

| 仿真时间 | 提前解除组速度 | 纬度偏移 | 观测 |
|---:|---:|---:|---|
| 20 秒，解除前 | 0 m/s | 0.00180239° | 仍在停留点。 |
| 20.1 秒 | 20 m/s | 0.00362280° | 连续起步的参考值为 0.00182041°，相差约 200 米。 |
| 29.9 秒 | 20 m/s | 0.00538914° | 原到期时刻之前仍在行驶。 |
| 30.1 秒 | 20 m/s | 0.00542519° | 跨越原到期时刻的位移与参考组一致。 |

第 20.1 秒的位置已经追上继续组的同一仿真时刻。第 29.9、30.1、31 秒的采样速度和相对位移通过连续性检查。两次 AFSIM 2.9 运行的记录完全一致，验收命令在 `early_release_starts_from_hold_point` 报告失败并返回退出码 2。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_neutral_behavior --early-release
```

两次摘要和原始日志位于 `workspace/v3_m0a/neutral-behavior/` 下的 `early-release-ovns4y7y` 和 `early-release-infseny9`。默认快速回归通过，继续行驶、定点停留及到期恢复的记录与前次一致，摘要位于 `workspace/v3_m0a/regression/quick-5rww47jg/summary.json`。

### 提前解除的位置跳变根因

本机 AFSIM 2.9 的显式解除保留了暂停前的路径起始时刻，停留时间因此被计入恢复后的首次位置更新。解除指令当时的采样显示速度已恢复，位置仍在停留点。下一次位置更新才出现跳变。

源码中，脚本 `Unpause()` 传入 `aInterrupt=true`，恢复暂存的速度并清除暂停状态，原有路径和 `mPathStartTime` 继续参与位置更新。`UpdatePosition` 用当前仿真时刻减去原路径起始时刻取样。定时到期由 `TriggerUnpause` 传入 `false`，该分支从停留点重建到当前目标航点的路径，并将路径起始时刻设为恢复时刻。 [脚本入口](../afsim2.9en/swdev/src/core/wsf/source/script/WsfScriptPlatformClass.cpp) · [定时与显式解除分支](../afsim2.9en/swdev/src/core/wsf/source/mover/WsfRouteMover.cpp) · [位置更新与路径重建](../afsim2.9en/swdev/src/core/wsf/source/mover/WsfWaypointMover.cpp)

在场景副本中将停留开始时刻固定为第 10 秒。显式解除组原到期时刻为第 30 秒，分别在第 15、20、25 秒解除。每档定时组在同一时刻到期。记录显式解除前后同一仿真时刻的状态，以及 0.1 秒后两组的位置。

| 停留时长 | 两组恢复时刻 | 0.1 秒后显式解除组纬度偏移 | 0.1 秒后定时组纬度偏移 | 显式解除组多前进的距离 |
|---:|---:|---:|---:|---:|
| 5 秒 | 15 秒 | 0.00272161° | 0.00182041° | 约 100 米 |
| 10 秒 | 20 秒 | 0.00362280° | 0.00182041° | 约 200 米 |
| 15 秒 | 25 秒 | 0.00452400° | 0.00182041° | 约 300 米 |

三档各运行两次，逐条状态记录一致。显式解除组的后续位置与继续组在同一仿真时刻的位置相符。定时组与继续组通过相同行驶时间到达的位置相符。表中的距离由参考组的纬度变化和 20 m/s 巡航速度换算。

场景副本、六次原始日志和汇总保存在 `workspace/v3_m0a/neutral-behavior/early-release-clock-wjt4eobq/`。

### 保留原路线的巡航速度恢复

在同一无武装测试场景中，直接解除组和巡航速度恢复组都在第 10 秒起停留，原定第 30 秒到期。第 20 秒，直接解除组调用 `Unpause()`，巡航速度恢复组调用 `GoToSpeed(20.0, 0.0, true)`，恢复原巡航速度并保留活动路线。在该直线路段，速度命令从停留点重建路径及其起始时刻。 [速度命令的路径处理](../afsim2.9en/swdev/src/core/wsf/source/mover/WsfWaypointMover.cpp)

| 仿真时间 | 巡航速度恢复组速度 | 巡航速度恢复组纬度偏移 | 直接解除组纬度偏移 |
|---:|---:|---:|---:|
| 20 秒，恢复前 | 0 m/s | 0.00180239° | 0.00180239° |
| 20.1 秒 | 20 m/s | 0.00182041° | 0.00362280° |
| 29.9 秒 | 20 m/s | 0.00358676° | 0.00538914° |
| 30.1 秒 | 20 m/s | 0.00362280° | 0.00542519° |

巡航速度恢复组在相同累计行驶时间的位置与继续组一致。第 20、20.1、30.1 秒记录的两个航点坐标保持一致，跨过原到期时刻的相对位移符合参考轨迹。两次报告完全一致。直接解除组仍复现首次位置跳变。当前结果适用于本机 AFSIM 2.9 的这条双航点直线路段。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_neutral_behavior --cruise-resume
```

复跑摘要和日志位于 `workspace/v3_m0a/neutral-behavior/` 下的 `cruise-resume-pb7lzuwc` 和 `cruise-resume-690ta56o`。默认快速回归的摘要位于 `workspace/v3_m0a/regression/quick-iwamxov5/summary.json`。

### 转弯航点附近的巡航速度恢复

两辆无武装地面载具沿同一三航点路线以 20 m/s 先向北、再向东。恢复组在第 20 秒停留，距离转弯航点约 44 米，原定第 40 秒到期。第 30 秒使用保留路线的巡航速度命令恢复。中间航点的到达由绑定在该航点上的脚本记录。

| 观测 | 结果 |
|---|---|
| 停留至第 30 秒 | 恢复组保持原位置，速度为 0 m/s。 |
| 第 30.1 秒首次恢复采样 | 恢复至 20 m/s，位置与继续组第 20.1 秒一致。 |
| 原转弯航点 | 继续组在第 22.1925 秒触发一次，恢复组在第 32.1927 秒触发一次。 |
| 转弯后与原到期前后 | 第 34 秒已向东行驶，第 39.9 和 40.1 秒仍以 20 m/s 沿该路段行驶。 |

五个恢复后采样点按相同累计行驶时间与继续组对照，经纬度偏差均在 0.0000001° 容差内。各样本的活动路线均为三个航点。两次 AFSIM 2.9 摘要完全一致，校验器能识别漏记航点、重复触发和原到期时刻附近的轨迹偏差。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_neutral_behavior --turn-resume
```

复跑摘要和原始日志位于 `workspace/v3_m0a/neutral-behavior/` 下的 `turn-resume-_n4_n23w` 和 `turn-resume-fafvgzf4`。现有直线恢复用例和默认快速回归通过，快速摘要位于 `workspace/v3_m0a/regression/quick-6w80u1ln/summary.json`。

### 快速回归中的行为检查

无武装行为检查包含 `behavior` 的继续行驶、定点停留和到期自动恢复，`cruise_resume` 的直线恢复，以及 `turn_resume` 的转弯航点附近恢复。快速模式执行 24 次引擎运行，加跑当前 C++ 探针时为 27 次，其中包含两个只读工况和一个运动仲裁合约工况。完整模式也执行三项行为检查，共 300 次引擎运行。

```powershell
.\.venv\Scripts\python.exe -m tools.v3_m0a_mobility_regression --profile quick
```

回归目录中的 `summary.json` 分别记录三项检查的状态、故障字段和报告路径。`behavior.json`、`cruise_resume.json`、`turn_resume.json` 各自保留采样记录和引擎日志路径。直接解除导致的位置跳变仍可通过独立命令 `--early-release` 复现。

当前快速、含 C++ 读取探针的快速及完整模式均通过。摘要分别位于 `workspace/v3_m0a/regression/` 下的 `quick-ebu148s5`、`quick-kwz9tpv5` 和 `full-erej177p`。直线与转弯恢复的采样记录均与各自的独立实测一致。

在临时副本中让直线恢复改为直接解除，并移除转弯恢复组的航点记录脚本。回归以退出码 2 分别定位到 `cruise_resume` 的 `$.checks.early_release_starts_from_hold_point` 和 `turn_resume` 的 `$.checks.turn_waypoint_reached_after_hold`，两份引擎日志均保留。摘要位于 `workspace/v3_m0a/regression/resume-failures-t3x_pnfd/quick-n7fg348d/summary.json`。

在临时副本中将恢复时间推迟至第 31 秒。回归以退出码 2 报告 `$.checks.resume_restores_cruise_speed`，同时保留原始引擎日志。该次摘要位于 `workspace/v3_m0a/regression/behavior-failure-xmeq6lxh/quick-2w9ou22_/summary.json`。

独立构建脚本复验两个旧快照。`329d346` 导出 11 个文件，原有 23 次引擎运行通过。`004841f` 导出 13 个文件，原有 24 次引擎运行通过。摘要分别位于 `workspace/v3_m0a/isolated-regression/` 下的 `one-shot-75f3acc9` 和 `one-shot-21570ee5`。

## 无武装停留与恢复验收结论

**固定路线测试基准通过验收。** 适用范围为本机 AFSIM 2.9、种子 1、单线程、固定路线和 20 m/s 巡航速度。直线用例停在两航点之间，转弯用例停在三航点路线的入弯前约 44 米处。

| 工况 | 判定 | 验收证据 |
|---|---|---|
| 继续行驶、定点停留和到期恢复 | 通过 | 停留期间位置保持、速度为 0 m/s。到期后首个采样恢复至 20 m/s，位置与相同行驶时间的继续组相符。 |
| 直线上的巡航速度恢复 | 通过 | 从停留点连续起步，两个航点坐标一致，跨过原定到期时刻的位移符合参考轨迹。 |
| 入弯前的巡航速度恢复 | 通过 | 恢复后沿原轨迹过弯，原转弯航点触发一次，较继续组晚约 10 秒。过弯及原定到期附近的采样符合参考轨迹。 |
| 直接提前解除停留 | 位置连续性未通过 | 速度恢复后沿用旧路径计时，首次位置更新把停留时间计入位移。停留 5、10、15 秒后分别多前进约 100、200、300 米。 |

复核基于 `01b086b`。本次含 C++ 读取探针的 26 次快速运行及 51 项单元测试通过，三类行为采样与独立实测一致。工作区复跑使用已有诊断 DLL。完整 300 次回归与 15 文件 Git 快照独立构建的留存报告也已复核。 [本次快速回归摘要](../workspace/v3_m0a/regression/quick-4tczz7wi/summary.json) · [独立构建摘要](../workspace/v3_m0a/isolated-regression/one-shot-e1b158b8/isolation-summary.json)

本次使用 `--early-release` 复现了已知引擎限制，验收返回退出码 2，唯一失败项为 `early_release_starts_from_hold_point`。 [直接解除复跑摘要](../workspace/v3_m0a/neutral-behavior/early-release-sx62dkx3/summary.json)

### 单车定点停留 Gym 闭环

`AfsimNeutralDeliveryEnv` 在每次 `reset()` 时启动一个隔离的 SDK Release 进程。`step()` 通过标准输入发送 `CONTINUE`、`HOLD` 或 `RESUME`，引擎推进 1 个仿真秒后返回位置、速度、剩余距离和停留状态。停留会持续到显式恢复巡航。

固定任务在距起点 40 ± 1 米处要求连续停留 2 秒，再行驶到终点。满足停留要求并到达终点得 +1，跳过停留或超时得 −1。固定种子验收比较两次 Gym 轨迹和一条不停留的参考轨迹，检查停留期间的位置、恢复时的位移连续性和终局结果。

在仓库根目录使用与本地 AFSIM SDK 匹配的编译器构建。以下命令针对当前的 Visual Studio 2019 x64 SDK。

```powershell
cmake -S cpp_plugin/neutral_delivery -B workspace/neutral_delivery/plugin-build -G 'Visual Studio 16 2019' -A x64
cmake --build workspace/neutral_delivery/plugin-build --config Release
.\.venv\Scripts\python.exe -m tools.check_neutral_delivery --seed 42
.\.venv\Scripts\python.exe -m pytest tests/test_neutral_delivery_env.py -q
```

验收工具打印摘要路径。摘要记录两次固定轨迹、参考轨迹和各次运行的原始日志目录。pytest 的实机测试需要 SDK 的 `mission.exe` 和上述插件 DLL。

### 单车规则基线与 PPO 对照

规则策略读取 Gym 观测。进入停留区时选择 `HOLD`，停满 2 秒后才选择 `RESUME`。默认评估 20 局，分别报告送达、漏停和超时。

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --episodes 20
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --episodes 20 --ppo-steps 8192 --training-reward progress
```

PPO 使用单独的训练环境，归一化观测后送入网络。默认的 `terminal` 训练奖励沿用任务原始奖励，`progress` 另外提供行进、有效停留和时间反馈。训练前的初始模型、训练后重新从 `ppo.zip` 加载的模型，以及规则策略，都用相同评估种子和原始任务奖励计分。摘要保存在 `workspace/neutral_delivery/benchmark/`，并记录最近的随机动作训练局数和送达数。更换评估种子仍使用同一固定路线。

本次规则基线 20/20 送达，平均 8 秒。PPO 用原始奖励训练 2,048 步后，确定性评估 20 局全部超时。改用过程反馈训练 2,048 步后，确定性评估 20 局全部漏停。过程反馈训练到 8,192 步后，最近 100 局训练采样送达 59 局，重载同一模型后以随机动作另评 20 局送达 11 局。确定性评估仍 20 局全部超时，轨迹显示停满后持续选择 `CONTINUE`，车辆未恢复巡航。[8,192 步评估摘要](../workspace/neutral_delivery/benchmark/run-kt8zfqes/summary.json)

#### 按行驶与停留状态解释动作

`--policy-actions phase` 将 PPO 输出换成 `MAINTAIN` 和 `SWITCH`。维持状态对应 `CONTINUE`。切换状态在行驶时对应 `HOLD`，在停留时对应 `RESUME`。映射只读取当前停留状态，停留位置和恢复时机仍由模型选择。默认模式 `native` 继续使用原来的三个动作。规则基线和模型评估都执行原始 Gym 任务并保留实际发给引擎的动作记录。

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --episodes 20 --ppo-steps 8192 --training-reward progress --policy-actions phase
```

`--include-stop-zone` 在 PPO 的归一化观测后追加一位，表示当前位置是否在 40 ± 1 米的停留区，保留基础 Gym 观测和任务奖励。训练和重载评估使用相同的动作映射和观测转换。摘要记录模型的输入字段和动作模式。

在相同的 8,192 步预算和过程奖励下，只更换动作映射的两个训练种子（42 和 43）都在确定性评估中得到 0/20，车辆停在起点。给种子 42 增加停留区观测后，车辆在正确位置停了两秒，仍持续选择 `CONTINUE` 直到超时。

`departure` 训练奖励把原有停留奖励的一半推迟到有效停满并驶出停留区后发放。这份奖励按状态差值计算，继续等候或在之后的路段反复停车不会再次发放。

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --episodes 20 --ppo-steps 8192 --training-reward departure --policy-actions phase --include-stop-zone
```

加入驶离奖励后，训练种子 42 和 43 的最近 100 局采样分别送达 70 和 93 局。两份权重重载后做确定性评估仍为 0/20，车辆都在正确位置停满两秒后超时。用训练种子 43 的冻结权重和动作采样种子 1043 评估，同一组 20 局全部送达。模型在停满两秒的观测上给恢复动作的概率为 39.37%，因此确定性选择仍会维持停留。[种子 42 摘要](../workspace/neutral_delivery/benchmark/run-xqjel4v8/summary.json) · [种子 43 摘要](../workspace/neutral_delivery/benchmark/run-l4raqyd0/summary.json)

用训练种子 42 的权重做单局诊断，只在停满后替换一次动作，发出 `RESUME`。模型随后自行完成剩余路线，整局用时 8 秒。这局仅用于验证恢复后的行驶能力，不计入模型评估。

#### 规则示范预训练与 PPO 微调

`--imitation-episodes` 从规则策略的实机运行采集状态和动作标签。示范种子与训练初始化种子及评估种子分开。监督阶段训练 PPO 的策略网络，保存 `imitation.zip` 后重载评估，再进行在线 PPO 微调并保存和重载 `ppo.zip`。初始模型、模仿模型和微调模型都在原任务上进行确定性评估。

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --episodes 20 --train-seed 42 --ppo-steps 2048 --training-reward departure --policy-actions phase --include-stop-zone --imitation-episodes 8 --ppo-learning-rate 0.00003
```

将 `--train-seed` 改为 43 可复跑第二组初始化。两组分别使用 8 局示范，每组共 64 个状态动作样本。固定路线上的示范会重复相同的任务状态。

本次两个初始化的未训练模型均为 0/20。模仿模型重载后均为 20/20，经过 2,048 步 PPO 微调并重载后仍为 20/20，平均 8 个仿真秒。示范种子为 1020–1027，评估种子为 1000–1019。这轮验证覆盖固定路线上的模仿与微调，结果未覆盖新路线。另以原生三动作模式做了 128 步冒烟测试，模仿后与微调后均为 2/2。 [种子 42 摘要](../workspace/neutral_delivery/benchmark/run-phxx9qgt/summary.json) · [种子 43 摘要](../workspace/neutral_delivery/benchmark/run-mb2ommjt/summary.json)

#### 冻结权重的路线长度对照

评估工具从训练报告所在目录加载 `ppo.zip`，核对动作模式和观测字段。它先复跑原长约 111.12 米的直线，再只移动终点，生成 80、95、118 米三种训练未使用的长度。停车要求为距起点 40 ± 1 米处连续停留两秒。规则策略和冻结 PPO 使用同一组评估种子 2000–2019，PPO 全程使用确定性动作。工具记录引擎实测长度和评估前后的检查点 SHA-256。

```powershell
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report workspace/neutral_delivery/benchmark/run-phxx9qgt/summary.json --benchmark-report workspace/neutral_delivery/benchmark/run-mb2ommjt/summary.json --route-m 80 95 118 --episodes 20 --eval-seed 2000
```

原路线和三条未见长度上，规则和两个冻结模型分别都做到 20/20 送达。80、95、118 米三条路线的送达时间分别为 6、7、8 仿真秒，240 局均停满两秒，模型文件哈希一致。当前证据覆盖直线长度变化，尚未覆盖停留区位置、速度或路线形状变化。 [完整对照摘要](../workspace/neutral_delivery/route-evaluation/run-nl98iduk/summary.json)

#### 冻结权重的停车点位置对照

`--stop-m` 固定原路线长度，仅移动停留区。模型已有的 `in_stop_zone` 输入按当前停留区计算，停车成功也由环境按同一个目标位置判定。检查点和原始任务奖励沿用路线长度对照。

```powershell
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report workspace/neutral_delivery/benchmark/run-phxx9qgt/summary.json --benchmark-report workspace/neutral_delivery/benchmark/run-mb2ommjt/summary.json --stop-m 20 60 --episodes 20 --eval-seed 3000
```

20、40、60 米三个停车点上，规则基线和两个冻结模型分别各 20/20 送达，均用时 8 个仿真秒。三处实测停留位置分别约为 20.03、40.06、60.08 米，全部停满两秒。评估前后的检查点哈希一致。 [停车点对照摘要](../workspace/neutral_delivery/route-evaluation/run-1fohhgie/summary.json)

首轮新停车点验收发现车辆在终点停止后，SDK 距离接口仍可能报约 0.134 米。无武装插件将近距离角度计算改为使用向量叉积和点积的 `atan2`，保留 0.1 米到达门槛。重新构建 Release 后，原固定轨迹与路线长度冒烟复验均通过。

#### 无武装 Gym 并行吞吐

固定单车路线和规则动作。每个并行组每轮使用同一批 32 个种子，共三轮，轮换组别顺序。吞吐按成功送达且轨迹完整的 Gym 步数除以墙钟时间，计入 `reset()`、`step()` 和引擎退出。每局还检查引擎退出码、标准错误日志及逐帧记录，按种子与串行基准比较。

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery_parallel --workers 1 2 4 --episodes 32 --rounds 3 --seed 4000
```

内存指标是约每 10 毫秒采样的 Python 协调进程与活跃 mission 进程工作集之和的峰值。共享页可能重复计入。报告保留逐批吞吐、失败率、采样覆盖和串行轨迹摘要。

| 并行实例 | 中位步数/秒 | 相对串行 | 合计工作集峰值 | 失败局数 |
|---|---:|---:|---:|---:|
| 1 | 45.56 | 1.00 倍 | 89.1 MiB | 0/96 |
| 2 | 80.05 | 1.76 倍 | 136.7 MiB | 0/96 |
| 4 | 133.13 | 2.92 倍 | 225.9 MiB | 0/96 |

本机为 Windows、32 逻辑处理器。288 局全部送达，每个引擎进程退出码均为 0，逐帧记录均与同种子的串行结果一致。内存采样覆盖每一局，并观测到各组要求的满并发。4 实例是这组单车采样配置中最快的。下一步在无武装 PPO 采样器中对照 1 和 4 实例，量出加入推理和更新后的实际加速。 [正式测量摘要](../workspace/neutral_delivery/throughput/run-raem7ctb/summary.json)

#### 无武装 PPO 串行与四实例对照

`--ppo-workers 1` 使用单实例向量环境，`--ppo-workers 4` 使用四个独立子进程。每批采样总量固定为 128 步，分别对应每实例 128 步和 32 步。两组从同一份 `imitation.zip` 载入策略权重，使用新初始化的 PPO 优化器，记录微调前的权重哈希。每组独立训练 2,048 步，保存并重载最终权重做确定性评估。

```powershell
foreach ($deliveryWorkers in @(1, 4)) {
    .\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --episodes 20 --train-seed 42 --ppo-steps 2048 --ppo-workers $deliveryWorkers --training-reward departure --policy-actions phase --include-stop-zone --initial-imitation-report workspace/neutral_delivery/benchmark/run-phxx9qgt/summary.json --ppo-learning-rate 0.00003
}
```

报告分别记录 `learn()` 墙钟时间、采样回合耗时、其余训练耗时，以及向量环境启停开销。采样回合计入模型推理与环境交互。送达率在训练计时之外测量。

| 实例 | 采样回合耗时 | `learn()` 耗时 | 含向量环境启停 |
|---|---:|---:|---:|
| 1 | 45.57 秒 | 46.33 秒 | 46.35 秒 |
| 4 | 19.17 秒 | 19.90 秒 | 22.42 秒 |

本机这次对照的初始策略权重和源检查点哈希一致，两组完成 16 批采样、2,048 步。4 实例的训练加速为 2.33 倍，含向量环境启停为 2.07 倍。两份最终模型重载后在原任务上各 20/20 送达，在训练未使用的 20 米与 60 米停车点上也各 40/40 送达。 [串行训练摘要](../workspace/neutral_delivery/benchmark/run-n9yd9tan/summary.json) · [四实例训练摘要](../workspace/neutral_delivery/benchmark/run-ai9m_idt/summary.json) · [冻结模型停车点复验](../workspace/neutral_delivery/route-evaluation/run-j_gs32bv/summary.json)

#### 多路线与停车点的混合训练

每个训练实例在回合重置时轮换任务，从不同的组合开始。路线模板、停车判定、模型的 `in_stop_zone` 输入和驶离奖励都使用当前回合的配置。训练组合为 80/20、80/40、95/40、95/60、118/40、118/60；前一个数字是路线长度，后一个是停车点，单位为米。

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --episodes 20 --train-seed 42 --ppo-steps 2048 --ppo-workers 4 --training-reward departure --policy-actions phase --include-stop-zone --initial-imitation-report workspace/neutral_delivery/benchmark/run-phxx9qgt/summary.json --ppo-learning-rate 0.00003 --training-case 80 20 --training-case 80 40 --training-case 95 40 --training-case 95 60 --training-case 118 40 --training-case 118 60
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report workspace/neutral_delivery/benchmark/run-ai9m_idt/summary.json --benchmark-report workspace/neutral_delivery/benchmark/run-ztfrw0qb/summary.json --case 80 60 --case 95 20 --case 118 20 --episodes 20 --eval-seed 5000
```

固定路线组和混合组从相同的策略权重出发，各用 4 实例采样 2,048 步，均为 16 个更新批次。评估重载两份权重，先复跑原任务，再比较三组留出组合。评估程序核对两份报告的训练组合，拒绝与训练组合重合的留出项。

混合组每个训练组合完成 44–46 局，共 271 局。固定路线模型、混合模型和规则基线在三组留出组合上均各 60/60 送达，对应三种长度的用时均为 6、7、8 个仿真秒。原任务也各 20/20 送达。三组留出组合与两组训练配置均无重叠，两份模型评估前后的哈希一致。本轮的送达率和用时无法区分两种训练配置。 [混合训练摘要](../workspace/neutral_delivery/benchmark/run-ztfrw0qb/summary.json) · [留出组合对照](../workspace/neutral_delivery/route-evaluation/run-tiehkosb/summary.json)

#### 冻结权重的巡航速度对照

`--speed-mps` 固定 111.12 米直线和 40 米停车点，仅改变路线航点的巡航速度。无武装插件从路线读取巡航速度，并用同一个速度恢复行驶。评估记录引擎实测的起步速度、首次恢复速度和已验证的停车位置，检查两份冻结权重评估前后的哈希。

```powershell
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report workspace/neutral_delivery/benchmark/run-ai9m_idt/summary.json --benchmark-report workspace/neutral_delivery/benchmark/run-ztfrw0qb/summary.json --speed-mps 10 --episodes 20 --eval-seed 6000
```

20 m/s 对照组和 10 m/s 留出组各 60 局，均完成送达。两组实测停车位置都约为 40.06 米，恢复速度分别为 20 和 10 m/s，用时分别为 8 和 14 个仿真秒。固定路线模型与混合训练模型在 10 m/s 上均 20/20，送达率和用时相同。完整 pytest 共 100 项通过，原固定轨迹和长度／停车点组合的冒烟复验也通过。 [速度对照摘要](../workspace/neutral_delivery/route-evaluation/run-5opgm496/summary.json)

#### 冻结权重的单弯路线对照

`--bend-m 30` 在沿程约 30 米处加入一个向东的直角转弯，保留约 111.12 米的总路线长度、20 m/s 巡航速度和沿程 40 米停车点。无武装插件按车辆在两段路线上的投影计算累计距离和剩余路程，并记录车辆进入第二段时的坐标。到达判定还检验离终点的实际距离。AFSIM 的路线移动器负责转弯，策略继续负责行驶、停车和恢复的动作选择。

```powershell
cmake --build workspace/neutral_delivery/plugin-build --config Release
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report workspace/neutral_delivery/benchmark/run-ai9m_idt/summary.json --benchmark-report workspace/neutral_delivery/benchmark/run-ztfrw0qb/summary.json --bend-m 30 --episodes 20 --eval-seed 7000
```

在原直线和单弯路线上，规则基线与两份冻结模型均分别 20/20 送达，均用时 8 个仿真秒。单弯实测总长约 111.12 米，60 局均进入第二段，沿程距离没有回退，在沿程约 40.02 米处停满两秒，随后恢复至 20 m/s。两份检查点的哈希保持一致。Release 重建、102 项 pytest、原固定轨迹验收及 10 m/s 冒烟复验均通过。 [单弯对照摘要](../workspace/neutral_delivery/route-evaluation/run-m19_jhud/summary.json)

#### 单弯路线的双站配送基线

`--two-stop-bend` 沿用 111.12 米路线、30 米弯道和 20 m/s 巡航速度，要求车辆在沿程 20 ± 1 米和 60 ± 1 米处依次连续停留两秒。双站观测增加 `stops_completed`。每站完成时记录位置和仿真时间，驶出当前站后切换停车目标。规则和 PPO 使用同一套完成判定。

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --two-stop-bend --episodes 20 --eval-seed 8000
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --two-stop-bend --episodes 20 --eval-seed 8000 --train-seed 42 --ppo-steps 2048 --ppo-workers 4 --training-reward departure --policy-actions phase --include-stop-zone --imitation-episodes 8 --ppo-learning-rate 0.00003
```

规则基线 20/20 送达。车辆在沿程约 20.03 米和 59.96 米处各完成一次有效停留，分别在第 3 和第 7 仿真秒停满，全程 10 秒。实机回归覆盖延长第一站停留和只停其中一站，前者每站仍只计一次，后者到达终点时均判为漏停。[规则基线摘要](../workspace/neutral_delivery/benchmark/run-h_hl9d1i/summary.json)

种子 42 的初始 PPO 评估为 0/20。用种子 8020–8027 采集 8 局规则示范，共 80 个样本。模仿训练后的模型和 4 实例采样 2,048 步微调后的模型从磁盘重载后，使用确定性动作在评估种子 8000–8019 上分别 20/20 送达，均用时 10 秒。此次评估覆盖同一条双站路线和一个训练初始化。[训练对照摘要](../workspace/neutral_delivery/benchmark/run-7_pecfhz/summary.json)

#### 冻结双站模型的单因素留出对照

评估重载上述 PPO，使用确定性动作。各组先复跑原双站路线，再单独改变总长、第二站位置或巡航速度。规则和 PPO 在每个工况使用相同的评估种子 8200–8219。评估逐站核对有效停留的位置、顺序和时间，记录两次恢复速度，并复核权重文件哈希。

```powershell
$dualStopReport = 'workspace/neutral_delivery/benchmark/run-7_pecfhz/summary.json'
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report $dualStopReport --two-stop-bend --route-m 95 --episodes 20 --eval-seed 8200
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report $dualStopReport --two-stop-bend --second-stop-m 80 --episodes 20 --eval-seed 8200
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report $dualStopReport --two-stop-bend --speed-mps 10 --episodes 20 --eval-seed 8200
```

| 工况 | 规则送达 | PPO 送达 | 两站实测位置 | 用时 | 摘要 |
|---|---:|---:|---|---:|---|
| 原路线 | 20/20 | 20/20 | 20.03 米、59.96 米 | 10 秒 | 同各组对照报告 |
| 路线缩短至 95 米 | 20/20 | 20/20 | 20.03 米、59.96 米 | 9 秒 | [长度对照](../workspace/neutral_delivery/route-evaluation/run-1tmn3y33/summary.json) |
| 第二站移至 80 米 | 20/20 | 20/20 | 20.03 米、79.91 米 | 10 秒 | [站点对照](../workspace/neutral_delivery/route-evaluation/run-tpnqmzjo/summary.json) |
| 巡航降至 10 m/s | 20/20 | 20/20 | 20.03 米、59.96 米 | 16 秒 | [速度对照](../workspace/neutral_delivery/route-evaluation/run-4tg7ulq1/summary.json) |

三个留出工况中，规则和 PPO 的 120 局均依次在两个站点各停满两秒。长度组和站点组的两次恢复速度均为 20 m/s，低速组均为 10 m/s。各组评估前后的权重哈希一致。这轮证据覆盖一份权重在三个单因素变化下的表现。

#### 冻结双站模型的组合留出对照

组合工况保留沿程 30 米弯道和 20 米第一站，同时将总长缩短为 95 米、第二站移至 80 米、巡航降至 10 m/s。评估重载同一份 PPO，规则和确定性 PPO 在原工况与组合工况中均使用种子 8400–8419。

```powershell
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report workspace/neutral_delivery/benchmark/run-7_pecfhz/summary.json --two-stop-bend --two-stop-case 95 20 80 10 --episodes 20 --eval-seed 8400
```

两个工况中，规则和 PPO 各 20/20 送达。原工况用时 10 秒。组合工况用时 14 秒，在约 20.03 米和 79.91 米处各停满两秒，分别于第 4 和第 12 仿真秒完成停留，两次都恢复到 10 m/s。四组 80 局均记录了转弯及单调沿程进度，评估前后权重哈希一致。结果覆盖一份冻结权重和一个组合工况。49 项无武装配送测试及旧单站组合的实机抽测通过。[组合留出摘要](../workspace/neutral_delivery/route-evaluation/run-gw8_esxp/summary.json)

#### 双站模型的跨训练种子复验

训练种子 43 沿用种子 42 的任务、80 条规则示范样本、观测、奖励和超参数。两组均用 4 实例采样 2,048 步，共 16 个采样批次。种子 43 的未训练模型在原任务 20 局均超时，模仿训练后和 PPO 微调后重载模型均 20/20 送达。两组 PPO 微调前的策略哈希不同。[种子 43 训练摘要](../workspace/neutral_delivery/benchmark/run-je25ccyc/summary.json)

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --two-stop-bend --episodes 20 --eval-seed 8000 --train-seed 43 --ppo-steps 2048 --ppo-workers 4 --training-reward departure --policy-actions phase --include-stop-zone --imitation-episodes 8 --ppo-learning-rate 0.00003
.\.venv\Scripts\python.exe -m tools.evaluate_neutral_delivery_routes --benchmark-report workspace/neutral_delivery/benchmark/run-7_pecfhz/summary.json --benchmark-report workspace/neutral_delivery/benchmark/run-je25ccyc/summary.json --two-stop-bend --two-stop-case 95 20 80 10 --episodes 20 --eval-seed 8500
```

| 工况 | 规则 | PPO 种子 42 | PPO 种子 43 | 用时 |
|---|---:|---:|---:|---:|
| 原工况 | 20/20 | 20/20 | 20/20 | 10 秒 |
| 95 米、20/80 米双站、10 m/s | 20/20 | 20/20 | 20/20 | 14 秒 |

冻结评估使用种子 8500–8519。同一工况下，规则和两份模型的动作序列、各站停留以及恢复速度一致。120 局全部按顺序停满两秒后送达，两个检查点各自的评估前后哈希一致。结果覆盖两个训练种子以及同一原工况和组合工况。[跨种子评估摘要](../workspace/neutral_delivery/route-evaluation/run-d1b7rgmc/summary.json)

#### 无武装双站 Gym 的高并发吞吐

使用 30 米弯道、20/60 米双站和 20 m/s 巡航速度的无武装任务，按规则策略执行。各档每轮跑同一批 32 个种子，三轮轮换执行顺序。吞吐按有效 Gym 步数除以每批墙钟时间，计入重置、交互和引擎退出。合计工作集为 Python 协调进程与活跃引擎工作集的采样峰值，目标采样间隔 10 ms，共享页可能重复计入。

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery_parallel --two-stop-bend --workers 1 2 4 8 16 --episodes 32 --rounds 3 --seed 8600
```

| 并行实例 | 中位步数/秒 | 相对串行 | 合计工作集峰值 | 失败局数 |
|---:|---:|---:|---:|---:|
| 1 | 55.99 | 1.00 倍 | 90.31 MiB | 0/96 |
| 2 | 108.06 | 1.93 倍 | 137.86 MiB | 0/96 |
| 4 | 180.89 | 3.23 倍 | 234.57 MiB | 0/96 |
| 8 | 263.00 | 4.70 倍 | 367.10 MiB | 0/96 |
| 16 | 304.82 | 5.44 倍 | 641.25 MiB | 0/96 |

在本机 32 个逻辑处理器上，480 局共完成 4,800 个有效 Gym 步，每局的状态帧和弯道轨迹均与同种子的串行结果一致。工作集采样覆盖所有进程，每批都实测达到设定并发。相比 8 实例，16 实例的中位吞吐增加 15.9%，合计工作集峰值增加 74.7%。8 实例适合作为后续无武装 PPO 的并发起点，16 实例作为速度对照。本轮计时范围为规则策略的 Gym 交互，PPO 推理和参数更新的开销需在训练对照中测量。无武装配送测试 50 项通过。[五档吞吐摘要](../workspace/neutral_delivery/throughput/run-pkz831tr/summary.json)

#### 无武装双站 PPO 并行配置

8 实例和 16 实例各做一次端到端测量，两组从同一份模仿权重初始化 PPO，使用训练种子 42、2,048 个总采样步和每批 128 步。两组的源检查点哈希、初始策略哈希及更新批次数一致。训练耗时包含向量环境创建、`learn()` 和关闭。内存按约 50 ms 周期采样整次基准运行的 Python 和引擎进程树工作集总和，包含可能重复计入的共享页。

```powershell
foreach ($deliveryWorkers in @(8, 16)) {
    .\.venv\Scripts\python.exe -m tools.benchmark_neutral_delivery --two-stop-bend --episodes 20 --eval-seed 8700 --train-seed 42 --ppo-steps 2048 --ppo-workers $deliveryWorkers --training-reward departure --policy-actions phase --include-stop-zone --initial-imitation-report workspace/neutral_delivery/benchmark/run-7_pecfhz/summary.json --ppo-learning-rate 0.00003
}
```

| 实例 | 采样回合耗时 | `learn()` 耗时 | 含向量环境启停 | 进程树工作集峰值 | 重载后送达 |
|---:|---:|---:|---:|---:|---:|
| 8 | 13.76 秒 | 14.52 秒 | 19.35 秒 | 2.24 GiB | 20/20 |
| 16 | 8.80 秒 | 9.78 秒 | 17.75 秒 | 4.19 GiB | 20/20 |

本机短训中，16 实例节省 1.60 秒，工作集峰值增加约 87%。无武装双站 PPO 默认 8 实例，可用 `--ppo-workers` 覆盖。两组均观察到设定数量的并发引擎。本轮完成无武装双站的训练并行选型。[进程树测量](../workspace/neutral_delivery/throughput/ppo-tree-flk7ffct/comparison.json) · [8 实例摘要](../workspace/neutral_delivery/benchmark/run-_hxkdymg/summary.json) · [16 实例摘要](../workspace/neutral_delivery/benchmark/run-hlb76vji/summary.json)

## M0a 出口条件核对

原方案要求三项前置验证全部满足后才能进入 M0b。运动仲裁接口已经定型；四技能微场景已证明执行语义可观测，但完整联合 A/B 结局与目标工作负载的吞吐取舍尚未完成。**当前阶段保持在 M0a。** [V3 最终技术方案第 10.1 节](AFSIM_V3_最终技术方案.md)

| 出口条件 | 状态 | 已有证据 | 缺口 |
|---|---|---|---|
| Spike 1 仲裁接口定型 | 通过 | 控制权、严格递增序号、抢占、稳定回执、拒绝不变式和路线恢复规则已冻结；C++→脚本→mover→回执→C++ 的业务链完成两次确定性真引擎验收。 | M0b 按冻结规范实现正式仲裁器，并补批量 ACT 和故障注入。 |
| Spike 2 技能语义 | 部分覆盖 | DTED/平地四技能微场景各复跑 10 次；`ADVANCE_COVER`、`EVADE_NOTCH`、`SEARCH_ACTIVE`、`EMCON_SILENT` 均产生可观测且确定的 mover、传感器或航迹变化。 | 完整 `2 机 + 2 坦 vs 防空 + 2 坦` 编成、真实雷达/SEAD 作用链及两个固定剧本的结局分布尚未验收。 |
| Spike 3 吞吐与栅格成本 | 部分覆盖 | 已复核 216 次无武装多车运行、480 局无武装双站 Gym 五档并发实测、双站 PPO 并行选型，以及独立数值网格两轮整表与分块对照。 | 原方案目标工作负载下的性能取舍尚未确认。 |

**收尾结论**：无武装双站基线与训练并行选型已结项。正式 M0a 保持待退出，原方案仍需联合场景 A/B 与对应负载的验收证据。

### 出口核对复跑（1854f09）

| 验证内容 | 结果 | 本机证据 |
|---|---|---|
| 无武装快速回归及 C++ 读取探针 | 23 次引擎运行通过，C++ 部分使用本机已有的诊断 DLL。 | `workspace/v3_m0a/regression/quick-zpbnhfk2/summary.json` |
| 路线冲突与失败回退 | 全部检查通过，18 条记录与前次实测一致。 | `workspace/v3_m0a/route-conflict/conflict-15ww8q6i/summary.json` |
| C++ 固定标记回显 | 通过，发布和采样记录与前次实测一致。 | `workspace/v3_m0a/auxdata-probe-runs/auxdata-1c0lg5o1/summary.json` |
| 257×257 网格分块 | 整表与 128 行分块各计时 3 次，总和一致，覆盖最后一块只有 1 行的情况。 | `workspace/v3_m0a/m0a-exit-grid-smoke.json` |
| 项目单元测试 | 51 项通过。 | `.\.venv\Scripts\python.exe -m pytest -q` |

历史证据复核了仓库外 297 次无武装完整回归和独立构建后的 23 次快速回归摘要。并发及网格性能数字沿用前述留存报告，出口核对时的网格复跑确认了分块路径和结果校验。
