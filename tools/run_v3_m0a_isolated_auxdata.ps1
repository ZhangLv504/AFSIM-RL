[CmdletBinding()]
param(
    [string]$Revision = 'HEAD',
    [string]$AfsimRoot,
    [string]$PythonExe,
    [string]$ReportRoot
)

$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).ProviderPath
if (-not $AfsimRoot) { $AfsimRoot = Join-Path $projectRoot 'afsim2.9en' }
if (-not $PythonExe) { $PythonExe = Join-Path $projectRoot '.venv/Scripts/python.exe' }
if (-not $ReportRoot) { $ReportRoot = Join-Path $projectRoot 'workspace/v3_m0a/isolated-regression' }

function Invoke-LoggedStep([string]$Program, [string[]]$CommandArgs, [string]$LogPath) {
    New-Item -ItemType File -Path $LogPath | Out-Null
    $ErrorActionPreference = 'Continue'
    $PSNativeCommandUseErrorActionPreference = $false
    & $Program @CommandArgs 2>&1 | Tee-Object -FilePath $LogPath | Out-Host
    return $LASTEXITCODE
}

$sourceFiles = @(
    'tools/__init__.py',
    'tools/v3_m0a_mobility_regression.py',
    'tools/v3_m0a_spike1.py',
    'tools/v3_m0a_mobility_scale.py',
    'tools/v3_m0a_mobility_parallel.py',
    'tools/v3_m0a_auxdata_probe.py',
    'cpp_plugin/auxdata_probe/CMakeLists.txt',
    'cpp_plugin/auxdata_probe/AuxDataProbe.cpp',
    'scenarios/joint_air_ground/m0a_spike1_motion_arbitration.txt',
    'scenarios/joint_air_ground/m0a_auxdata_normal.txt',
    'scenarios/joint_air_ground/m0a_auxdata_wrong_type.txt'
)
$behaviorFiles = @(
    'tools/v3_m0a_neutral_behavior.py',
    'scenarios/joint_air_ground/m0a_neutral_continue_hold.txt',
    'scenarios/joint_air_ground/m0a_neutral_early_release.txt',
    'scenarios/joint_air_ground/m0a_neutral_turn_resume.txt'
)
$motionContractFiles = @(
    'scenarios/joint_air_ground/m0a_motion_contract.txt'
)
$nonce = [guid]::NewGuid().ToString('N').Substring(0, 8)
$runFolder = (New-Item -ItemType Directory -Path (Join-Path $ReportRoot "one-shot-$nonce")).FullName
$results = [ordered]@{
    passed = $false
    requested_revision = $Revision
    source_commit = $null
    source_files = $sourceFiles
    snapshot = $null
    plugin = $null
    failed_step = $null
    error = $null
    logs = [ordered]@{}
    regression_summary = $null
}
$step = 'dependencies'
try {
    $gitExe = Get-Command git.exe -CommandType Application | Select-Object -First 1 -ExpandProperty Source
    $tarExe = Get-Command tar.exe -CommandType Application | Select-Object -First 1 -ExpandProperty Source
    $cmakeExe = Get-Command cmake.exe -CommandType Application | Select-Object -First 1 -ExpandProperty Source
    $sdkRoot = (Resolve-Path -LiteralPath $AfsimRoot).ProviderPath
    $pythonPath = (Get-Item -LiteralPath $PythonExe).FullName
    $standardMission = (Get-Item -LiteralPath (Join-Path $sdkRoot 'bin/mission.exe')).FullName
    $probeMission = (Get-Item -LiteralPath (Join-Path $sdkRoot 'swdev/src/build/Release/mission.exe')).FullName

    $step = 'revision'
    $sourceCommit = (& $gitExe -C $projectRoot rev-parse --verify --end-of-options "${Revision}^{commit}")
    if ($LASTEXITCODE -ne 0 -or $sourceCommit -notmatch '^[0-9a-f]{40}$') {
        throw "Cannot resolve revision '$Revision' to a commit."
    }
    $results.source_commit = $sourceCommit

    $step = 'snapshot'
    $committedBehaviorFiles = @(& $gitExe -C $projectRoot ls-tree -r --name-only $sourceCommit -- @behaviorFiles)
    if ($LASTEXITCODE -ne 0) {
        throw 'Cannot inspect the behavior probe files at the requested commit.'
    }
    $sourceFiles += $committedBehaviorFiles
    $committedMotionContractFiles = @(& $gitExe -C $projectRoot ls-tree -r --name-only $sourceCommit -- @motionContractFiles)
    if ($LASTEXITCODE -ne 0) {
        throw 'Cannot inspect the motion-contract probe files at the requested commit.'
    }
    $sourceFiles += $committedMotionContractFiles
    $results.source_files = $sourceFiles
    $tempRoot = [IO.Path]::GetFullPath((Join-Path ([IO.Path]::GetTempPath()) "m0ac-$nonce"))
    if ($tempRoot.StartsWith($projectRoot.TrimEnd('\') + '\', [StringComparison]::OrdinalIgnoreCase)) {
        throw 'The snapshot requires a temporary directory outside the development checkout.'
    }
    $sourceRoot = Join-Path $tempRoot 's'
    $buildRoot = Join-Path $tempRoot 'b'
    $archive = Join-Path $tempRoot 'src.tar'
    New-Item -ItemType Directory -Path $sourceRoot | Out-Null
    $results.snapshot = $sourceRoot
    $results.logs.archive = 'archive.log'
    $archiveArgs = @('-C', $projectRoot, 'archive', '--format=tar', "--output=$archive", $sourceCommit, '--') + $sourceFiles
    if ((Invoke-LoggedStep $gitExe $archiveArgs (Join-Path $runFolder $results.logs.archive)) -ne 0) {
        throw 'Git archive failed.'
    }
    $results.logs.extract = 'extract.log'
    if ((Invoke-LoggedStep $tarExe @('-xf', $archive, '-C', $sourceRoot) (Join-Path $runFolder $results.logs.extract)) -ne 0) {
        throw 'Archive extraction failed.'
    }
    if (@(Get-ChildItem -LiteralPath $sourceRoot -Recurse -File -Force).Count -ne $sourceFiles.Count) {
        throw 'The snapshot did not contain the expected source files.'
    }

    $step = 'configure'
    $results.logs.configure = 'configure.log'
    $configureArgs = @('-S', (Join-Path $sourceRoot 'cpp_plugin/auxdata_probe'), '-B', $buildRoot,
        '-G', 'Visual Studio 16 2019', '-A', 'x64', "-DAFSIM_ROOT=$sdkRoot")
    if ((Invoke-LoggedStep $cmakeExe $configureArgs (Join-Path $runFolder $results.logs.configure)) -ne 0) {
        throw 'CMake configuration failed.'
    }

    $step = 'build'
    $results.logs.build = 'build.log'
    if ((Invoke-LoggedStep $cmakeExe @('--build', $buildRoot, '--config', 'Release') (Join-Path $runFolder $results.logs.build)) -ne 0) {
        throw 'Release build failed.'
    }
    $probeDll = (Get-Item -LiteralPath (Join-Path $buildRoot 'Release/wsf_m0a_auxdata_probe.dll')).FullName
    $results.plugin = $probeDll

    $step = 'regression'
    $results.logs.regression = 'regression.log'
    $regressionRoot = Join-Path $runFolder 'regression'
    $regressionArgs = @('-s', '-m', 'tools.v3_m0a_mobility_regression', '--profile', 'quick',
        '--mission', $standardMission, '--with-auxdata', '--auxdata-mission', $probeMission,
        '--auxdata-plugin', $probeDll, '--out-dir', $regressionRoot)
    $originalPythonPath = [Environment]::GetEnvironmentVariable('PYTHONPATH', 'Process')
    $originalPythonHome = [Environment]::GetEnvironmentVariable('PYTHONHOME', 'Process')
    Push-Location -LiteralPath $sourceRoot
    try {
        [Environment]::SetEnvironmentVariable('PYTHONPATH', $null, 'Process')
        [Environment]::SetEnvironmentVariable('PYTHONHOME', $null, 'Process')
        $regressionCode = Invoke-LoggedStep $pythonPath $regressionArgs (Join-Path $runFolder $results.logs.regression)
    }
    finally {
        [Environment]::SetEnvironmentVariable('PYTHONPATH', $originalPythonPath, 'Process')
        [Environment]::SetEnvironmentVariable('PYTHONHOME', $originalPythonHome, 'Process')
        Pop-Location
    }

    if (Test-Path -LiteralPath $regressionRoot) {
        $reports = @(Get-ChildItem -LiteralPath $regressionRoot -Recurse -File -Filter 'summary.json')
        if ($reports.Count -eq 1) {
            $results.regression_summary = $reports[0].FullName
        }
    }
    if ($regressionCode -ne 0 -or -not $results.regression_summary) {
        throw "Quick regression failed (exit $regressionCode)."
    }
    $regression = Get-Content -LiteralPath $results.regression_summary -Raw -Encoding UTF8 | ConvertFrom-Json
    if (-not $regression.passed -or $regression.auxdata_probe.status -ne 'PASS') {
        throw 'The regression summary did not confirm an auxiliary-data probe pass.'
    }
    $results.passed = $true
}
catch {
    $results.failed_step = $step
    $results.error = $_.Exception.Message
    Write-Warning "$step failed. $($results.error)"
}

$summary = Join-Path $runFolder 'isolation-summary.json'
$results | ConvertTo-Json -Depth 5 | Set-Content -LiteralPath $summary -Encoding UTF8
Write-Output "isolation_summary=$summary"
if ($results.passed) { exit 0 }
exit 2
