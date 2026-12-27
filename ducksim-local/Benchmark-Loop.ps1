param(
    [int]$Runs = 3,
    [ValidateSet('TeleOp','Auto')][string]$Mode = 'TeleOp',
    [double]$Seconds,
    [double]$Warmup,
    [string]$OutFile,
    [string]$Baseline
)
$ErrorActionPreference = 'Stop'
$duckSim = if ($env:DUCKSIM_ROOT) { $env:DUCKSIM_ROOT } else { Join-Path $env:USERPROFILE 'Downloads/EVsim' }
$benchmark = Join-Path $duckSim 'scripts/benchmark.ps1'
$project = Split-Path -Parent $PSScriptRoot
& $benchmark -Project $project @PSBoundParameters
