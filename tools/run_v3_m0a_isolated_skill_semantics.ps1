[CmdletBinding()]
param(
    [string]$Revision = 'HEAD',
    [string]$AfsimRoot,
    [string]$PythonExe,
    [string]$ReportRoot,
    [int]$Repeat = 10
)

$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).ProviderPath
if (-not $AfsimRoot) { $AfsimRoot = Join-Path $projectRoot 'afsim2.9en' }
if (-not $PythonExe) { $PythonExe = Join-Path $projectRoot '.venv/Scripts/python.exe' }
if (-not $ReportRoot) { $ReportRoot = Join-Path $projectRoot 'workspace/v3_m0a/isolated-skill-semantics' }

function Invoke-LoggedStep([string]$Program, [string[]]$CommandArgs, [string]$LogPath) {
    New-Item -ItemType File -Path $LogPath | Out-Null
    $ErrorActionPreference = 'Continue'
    $PSNativeCommandUseErrorActionPreference = $false
    & $Program @CommandArgs 2>&1 | Tee-Object -FilePath $LogPath | Out-Host
    return $LASTEXITCODE
}

$sourceFiles = @(
    'tools/__init__.py',
    'tools/v3_m0a_spike1.py',
    'tools/v3_m0a_skill_semantics.py',
    'scenarios/joint_air_ground/m0a_skill_semantics.txt'
)
$nonce = [guid]::NewGuid().ToString('N').Substring(0, 8)
$runFolder = (New-Item -ItemType Directory -Path (Join-Path $ReportRoot "snapshot-$nonce")).FullName
$results = [ordered]@{
    passed = $false
    requested_revision = $Revision
    source_commit = $null
    source_files = $sourceFiles
    snapshot = $null
    repeat = $Repeat
    failed_step = $null
    error = $null
    logs = [ordered]@{}
    dted_summary = $null
    flat_summary = $null
}

$step = 'dependencies'
try {
    if ($Repeat -lt 1) { throw 'Repeat must be at least 1.' }
    $gitExe = Get-Command git.exe -CommandType Application | Select-Object -First 1 -ExpandProperty Source
    $tarExe = Get-Command tar.exe -CommandType Application | Select-Object -First 1 -ExpandProperty Source
    $pythonPath = (Get-Item -LiteralPath $PythonExe).FullName
    $sdkRoot = (Resolve-Path -LiteralPath $AfsimRoot).ProviderPath
    $mission = (Get-Item -LiteralPath (Join-Path $sdkRoot 'bin/mission.exe')).FullName
    $dtedRoot = (Get-Item -LiteralPath (Join-Path $sdkRoot 'demos/coverage_demos/dted')).FullName

    $step = 'revision'
    $sourceCommit = (& $gitExe -C $projectRoot rev-parse --verify --end-of-options "${Revision}^{commit}")
    if ($LASTEXITCODE -ne 0 -or $sourceCommit -notmatch '^[0-9a-f]{40}$') {
        throw "Cannot resolve revision '$Revision' to a commit."
    }
    $results.source_commit = $sourceCommit

    $step = 'snapshot'
    $tempRoot = [IO.Path]::GetFullPath((Join-Path ([IO.Path]::GetTempPath()) "m0as2-$nonce"))
    if ($tempRoot.StartsWith($projectRoot.TrimEnd('\') + '\', [StringComparison]::OrdinalIgnoreCase)) {
        throw 'The snapshot requires a temporary directory outside the development checkout.'
    }
    $sourceRoot = Join-Path $tempRoot 's'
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

    $scenario = Join-Path $sourceRoot 'scenarios/joint_air_ground/m0a_skill_semantics.txt'
    $originalPythonPath = [Environment]::GetEnvironmentVariable('PYTHONPATH', 'Process')
    $originalPythonHome = [Environment]::GetEnvironmentVariable('PYTHONHOME', 'Process')
    Push-Location -LiteralPath $sourceRoot
    try {
        [Environment]::SetEnvironmentVariable('PYTHONPATH', $null, 'Process')
        [Environment]::SetEnvironmentVariable('PYTHONHOME', $null, 'Process')

        $step = 'dted'
        $results.logs.dted = 'dted.log'
        $dtedSummary = Join-Path $runFolder 'dted-summary.json'
        $dtedArgs = @('-s', '-m', 'tools.v3_m0a_skill_semantics', '--mission', $mission,
            '--scenario', $scenario, '--dted-dir', $dtedRoot, '--repeat', $Repeat,
            '--out-dir', (Join-Path $runFolder 'dted-runs'), '--out', $dtedSummary)
        if ((Invoke-LoggedStep $pythonPath $dtedArgs (Join-Path $runFolder $results.logs.dted)) -ne 0) {
            throw 'DTED skill-semantics validation failed.'
        }
        $results.dted_summary = $dtedSummary

        $step = 'flat'
        $results.logs.flat = 'flat.log'
        $flatSummary = Join-Path $runFolder 'flat-summary.json'
        $flatArgs = @('-s', '-m', 'tools.v3_m0a_skill_semantics', '--mission', $mission,
            '--scenario', $scenario, '--flat', '--repeat', $Repeat,
            '--out-dir', (Join-Path $runFolder 'flat-runs'), '--out', $flatSummary)
        if ((Invoke-LoggedStep $pythonPath $flatArgs (Join-Path $runFolder $results.logs.flat)) -ne 0) {
            throw 'Flat skill-semantics validation failed.'
        }
        $results.flat_summary = $flatSummary
    }
    finally {
        [Environment]::SetEnvironmentVariable('PYTHONPATH', $originalPythonPath, 'Process')
        [Environment]::SetEnvironmentVariable('PYTHONHOME', $originalPythonHome, 'Process')
        Pop-Location
    }

    $dtedReport = Get-Content -LiteralPath $results.dted_summary -Raw -Encoding UTF8 | ConvertFrom-Json
    $flatReport = Get-Content -LiteralPath $results.flat_summary -Raw -Encoding UTF8 | ConvertFrom-Json
    if (-not $dtedReport.passed -or -not $dtedReport.records_identical) {
        throw 'DTED summary did not pass deterministic validation.'
    }
    if (-not $flatReport.passed -or -not $flatReport.records_identical) {
        throw 'Flat summary did not pass deterministic validation.'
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
