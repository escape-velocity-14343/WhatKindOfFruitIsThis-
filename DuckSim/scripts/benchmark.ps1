param(
    [Parameter(Mandatory)][string]$Project,
    [ValidateRange(1, 10)][int]$Runs = 3,
    [ValidateSet('TeleOp','Auto')][string]$Mode = 'TeleOp',
    [double]$Seconds,
    [double]$Warmup,
    [int]$LoopMs = 20,
    [int]$JitterMs = 0,
    [double]$BusMs = 2,
    [string]$OutFile,
    [string]$Baseline
)
$ErrorActionPreference = 'Stop'
$Seconds = if ($PSBoundParameters.ContainsKey('Seconds')) { $Seconds } elseif ($Mode -eq 'Auto') { 27 } else { 40 }
$Warmup = if ($PSBoundParameters.ContainsKey('Warmup')) { $Warmup } elseif ($Mode -eq 'Auto') { 2 } else { 8 }
$PSNativeCommandUseErrorActionPreference = $true
$jar = Join-Path $PSScriptRoot '../build/DuckSim.jar'
if (!(Test-Path -LiteralPath $jar)) { throw 'Build DuckSim with scripts/build.ps1 before benchmarking.' }
$java = if ($env:JAVA_HOME) { Join-Path $env:JAVA_HOME 'bin/java.exe' } else { 'java' }
$projectPath = (Resolve-Path -LiteralPath $Project).Path
$culture = [Globalization.CultureInfo]::InvariantCulture
$reports = @(for ($run = 1; $run -le $Runs; $run++) {
    $raw = & $java -jar $jar --benchmark $projectPath --mode $Mode --warmup $Warmup.ToString($culture) --seconds $Seconds.ToString($culture) --loop-ms $LoopMs --jitter-ms $JitterMs --bus-ms $BusMs.ToString($culture)
    ($raw -join [Environment]::NewLine) | ConvertFrom-Json
})
function Median([double[]]$Values) {
    $ordered = @($Values | Sort-Object)
    $middle = [int][Math]::Floor($ordered.Count / 2)
    if ($ordered.Count % 2 -eq 1) { return $ordered[$middle] }
    return ($ordered[$middle - 1] + $ordered[$middle]) / 2
}

$report = [ordered]@{
    schema = 1
    entry = $reports[0].entry
    scenario = $reports[0].scenario
    config = [ordered]@{ warmup_seconds = $Warmup; measured_seconds = $Seconds; loop_ms = $LoopMs; jitter_ms = $JitterMs; bus_ms = $BusMs }
    summary = [ordered]@{
        run_count = $Runs
        desktop_callback_p95_ms = Median @($reports | ForEach-Object { $_.desktop_callback_ms.p95 })
        simulated_bus_p95_ms = Median @($reports | ForEach-Object { $_.simulated_bus_ms.p95 })
        callback_plus_bus_p95_ms = Median @($reports | ForEach-Object { $_.callback_plus_bus_ms.p95 })
        simulated_loop_p95_ms = Median @($reports | ForEach-Object { $_.simulated_loop_interval_ms.p95 })
        distance_in = Median @($reports | ForEach-Object { $_.motion.distance_in })
    }
    runs = $reports
}

if ($Baseline) {
    $old = Get-Content -LiteralPath $Baseline -Raw | ConvertFrom-Json
    if ($old.schema -ne $report.schema -or $old.entry -ne $report.entry -or $old.scenario -ne $report.scenario) {
        throw 'Baseline must use the same benchmark schema, entry class, and input scenario.'
    }
    foreach ($key in $report.config.Keys) {
        if ($null -eq $old.config.$key -or [double]$old.config.$key -ne [double]$report.config[$key]) {
            throw "Baseline configuration differs for $key."
        }
    }
    $report.comparison = [ordered]@{
        desktop_callback_p95_delta_ms = [Math]::Round($report.summary.desktop_callback_p95_ms - $old.summary.desktop_callback_p95_ms, 6)
        simulated_bus_p95_delta_ms = [Math]::Round($report.summary.simulated_bus_p95_ms - $old.summary.simulated_bus_p95_ms, 6)
        callback_plus_bus_p95_delta_ms = [Math]::Round($report.summary.callback_plus_bus_p95_ms - $old.summary.callback_plus_bus_p95_ms, 6)
        distance_delta_in = [Math]::Round($report.summary.distance_in - $old.summary.distance_in, 4)
    }
}

$json = $report | ConvertTo-Json -Depth 8
if ($OutFile) { Set-Content -LiteralPath $OutFile -Value $json -Encoding utf8 }
$json
