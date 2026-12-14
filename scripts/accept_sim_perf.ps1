param(
    [string]$Nc = "C:/Users/Administrator/Desktop/UCUT Files/MoldInsert_VT/MoldInsert_VT/NC/O001_ucut_original.nc",
    [string]$Blank = "C:/Users/Administrator/Desktop/UCUT Files/MoldInsert_VT/MoldInsert_VT/Part/blank.stl",
    [int]$Workers = 19
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$benchS = Join-Path $root 'build/tests/sim/Release/bench_s_pipeline.exe'
$benchNc = Join-Path $root 'build/tests/sim/Release/bench_nc_milling.exe'

function Run-Bench([string[]]$Cmd) {
    $exe = $Cmd[0]
    $rest = @($Cmd | Select-Object -Skip 1)
    $out = & $exe @rest
    if ($LASTEXITCODE -ne 0) { throw "bench failed: $($Cmd -join ' ')" }
    return $out
}

function Parse-Perf([string[]]$Lines, [string]$Key) {
    $line = $Lines | Select-String -Pattern "$Key=([0-9.]+)" | Select-Object -First 1
    if (-not $line) { throw "missing $Key" }
    return [double]$line.Matches[0].Groups[1].Value
}

$results = @()

$s05 = Run-Bench @($benchS, '0.5', "$Workers", '1')
$wall = Parse-Perf $s05 'PERF_S_WALL_MS'
$cpu = Parse-Perf $s05 'PERF_S_CPU_UTIL'
$results += [pscustomobject]@{ Case = 'FinalOnly S 0.5'; WallMs = $wall; Cpu = $cpu; Gate = 'wall<=1100, cpu>=0.85' }
if ($wall -gt 1100 -or $cpu -lt 0.85) { throw "FinalOnly S 0.5 gate failed" }

$s10 = Run-Bench @($benchS, '1.0', "$Workers", '1')
$wall10 = Parse-Perf $s10 'PERF_S_WALL_MS'
$cpu10 = Parse-Perf $s10 'PERF_S_CPU_UTIL'
$results += [pscustomobject]@{ Case = 'FinalOnly S 1.0'; WallMs = $wall10; Cpu = $cpu10; Gate = 'wall<=400' }
if ($wall10 -gt 400) { throw "FinalOnly S 1.0 gate failed" }

$a05 = Run-Bench @($benchS, '0.5', "$Workers", '0')
$aWall = Parse-Perf $a05 'PERF_S_WALL_MS'
$aCpu = Parse-Perf $a05 'PERF_S_CPU_UTIL'
$results += [pscustomobject]@{ Case = 'Animated S 0.5'; WallMs = $aWall; Cpu = $aCpu; Gate = 'wall<=1800 (cpu deferred)' }
if ($aWall -gt 1800) { throw "Animated S 0.5 gate failed" }

$a10 = Run-Bench @($benchS, '1.0', "$Workers", '0')
$aWall10 = Parse-Perf $a10 'PERF_S_WALL_MS'
$aCpu10 = Parse-Perf $a10 'PERF_S_CPU_UTIL'
$results += [pscustomobject]@{ Case = 'Animated S 1.0'; WallMs = $aWall10; Cpu = $aCpu10; Gate = 'wall<=450' }
if ($aWall10 -gt 450) { throw "Animated S 1.0 gate failed" }

$nc = Run-Bench @($benchNc, $Nc, $Blank, '1.0', '200', '20', '1000', '0', '1')
$ncSim = Parse-Perf $nc 'PERF_NC_SIM_MS'
$ncRebuild = Parse-Perf $nc 'PERF_NC_REBUILD_MS'
$results += [pscustomobject]@{ Case = 'NC 200 FinalOnly'; WallMs = ($ncSim + $ncRebuild); Cpu = (Parse-Perf $nc 'PERF_NC_CPU_UTIL'); Gate = 'no regression <=4000 (batch deferred)' }
if (($ncSim + $ncRebuild) -gt 4000) { throw "NC regression gate failed" }

$results | Format-Table -AutoSize
Write-Output 'PERF ACCEPTANCE PASS'
