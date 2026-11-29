# ****************************************************************************
# AFSIMRL 探针一键运行脚本（使用源码树内集成插件）
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File cpp_plugin\run_probe.ps1
#   powershell -ExecutionPolicy Bypass -File cpp_plugin\run_probe.ps1 -MaxSteps 30 -Trace ""
# ****************************************************************************
param(
   [int]    $MaxSteps = 15,
   [string] $Trace    = '',
   [switch] $Rebuild
)

$ErrorActionPreference = 'Stop'

$pluginRoot = $PSScriptRoot
$projectRoot = Split-Path $pluginRoot -Parent
$afsimRoot = Join-Path $projectRoot 'afsim2.9en'
$missionExe = Join-Path $afsimRoot 'swdev\src\build\Release\mission.exe'
$scenario = Join-Path $projectRoot 'scenarios\air_to_air_1v1\probe_1v1.txt'
$msbuild = 'E:\Software\VS2019\MSBuild\Current\Bin\amd64\MSBuild.exe'
$integratedProject = Join-Path $afsimRoot 'swdev\src\build\build_wsf_rl_bridge\wsf_rl_bridge.vcxproj'
$integratedPlugin = Join-Path $afsimRoot 'swdev\src\build\Release\wsf_plugins\wsf_rl_bridge.dll'

if ($Rebuild -or -not (Test-Path $integratedPlugin))
{
   if (-not (Test-Path $integratedProject))
   {
      throw "未找到 $integratedProject，请先重新配置 AFSIM CMake 工程以发现 wsf_rl_bridge"
   }
   & $msbuild $integratedProject /t:Build /p:Configuration=Release /p:Platform=x64 `
      /p:BuildProjectReferences=false /m:1 /v:m
   if ($LASTEXITCODE -ne 0) { throw '插件编译失败' }
}

if (-not (Test-Path $missionExe))
{
   throw "未找到 $missionExe，请先完成 AFSIM 源码 Release x64 构建"
}

# 不设置 WSF_PLUGIN_PATH：mission 默认加载 Release/wsf_plugins 下的集成插件及官方插件。
# 只指向独立 plugin_stage 会跳过官方插件初始化，武器观察者不可用。
Remove-Item Env:\WSF_PLUGIN_PATH -ErrorAction SilentlyContinue
$env:WSF_RL_MAX_STEPS = "$MaxSteps"

if ([string]::IsNullOrEmpty($Trace))
{
   Remove-Item Env:\WSF_RL_TRACE -ErrorAction SilentlyContinue
}
else
{
   $env:WSF_RL_TRACE = $Trace
}

Write-Host "plugin          = $integratedPlugin"
Write-Host "scenario        = $scenario"
Write-Host "max_steps       = $MaxSteps"
Write-Host ''

Push-Location (Split-Path $missionExe -Parent)
try
{
   & $missionExe -es $scenario
   $exitCode = $LASTEXITCODE
}
finally
{
   Pop-Location
}

Write-Host ''
Write-Host "mission.exe exit code = $exitCode"
exit $exitCode
