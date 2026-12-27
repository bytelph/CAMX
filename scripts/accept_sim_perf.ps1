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

function Median([double[]]$Values) {
    $s = @($Values | Sort-Object)
    $n = $s.Count
    if ($n -eq 0) { throw "median of empty" }
    if ($n % 2 -eq 1) { return $s[[int](($n - 1) / 2)] }
    $hi = [int]($n / 2)
    return ($s[$hi - 1] + $s[$hi]) / 2.0
}

function Run-S-Bench([string]$Step, [string]$Mode) {
    $walls = @()
    $cpus = @()
    $phys = @()
    for ($i = 0; $i -lt 3; ++$i) {
        $out = Run-Bench @($benchS, $Step, "$Workers", $Mode)
        $walls += Parse-Perf $out 'PERF_S_WALL_MS'
        $cpus += Parse-Perf $out 'PERF_S_CPU_UTIL'
        $phys += Parse-Perf $out 'PERF_S_PHYSICAL_UTIL'
    }
    return [pscustomobject]@{ Wall = (Median $walls); Cpu = (Median $cpus);
                              Phys = (Median $phys) }
}

$results = @()

$s05 = Run-S-Bench '0.5' '1'
$results += [pscustomobject]@{ Case = 'FinalOnly S 0.5'; WallMs = $s05.Wall; Cpu = $s05.Cpu; Phys = $s05.Phys; Gate = 'wall<=1300, phys>=0.90' }
if ($s05.Wall -gt 1300 -or $s05.Phys -lt 0.90) { throw "FinalOnly S 0.5 gate failed" }

$s10 = Run-S-Bench '1.0' '1'
$results += [pscustomobject]@{ Case = 'FinalOnly S 1.0'; WallMs = $s10.Wall; Cpu = $s10.Cpu; Phys = $s10.Phys; Gate = 'wall<=700, phys>=0.85' }
if ($s10.Wall -gt 700 -or $s10.Phys -lt 0.85) { throw "FinalOnly S 1.0 gate failed" }

$a05 = Run-S-Bench '0.5' '0'
$results += [pscustomobject]@{ Case = 'Animated S 0.5'; WallMs = $a05.Wall; Cpu = $a05.Cpu; Phys = $a05.Phys; Gate = 'wall<=1800 (cpu deferred)' }
if ($a05.Wall -gt 1800) { throw "Animated S 0.5 gate failed" }

$a10 = Run-S-Bench '1.0' '0'
$results += [pscustomobject]@{ Case = 'Animated S 1.0'; WallMs = $a10.Wall; Cpu = $a10.Cpu; Phys = $a10.Phys; Gate = 'wall<=450' }
if ($a10.Wall -gt 450) { throw "Animated S 1.0 gate failed" }

$nc = Run-Bench @($benchNc, $Nc, $Blank, '1.0', '200', '20', '1000', '0', '1')
$ncSim = Parse-Perf $nc 'PERF_NC_SIM_MS'
$ncRebuild = Parse-Perf $nc 'PERF_NC_REBUILD_MS'
$results += [pscustomobject]@{ Case = 'NC 200 FinalOnly'; WallMs = ($ncSim + $ncRebuild); Cpu = (Parse-Perf $nc 'PERF_NC_CPU_UTIL'); Gate = 'no regression <=4000 (batch deferred)' }
if (($ncSim + $ncRebuild) -gt 4000) { throw "NC regression gate failed" }

$results | Format-Table -AutoSize
Write-Output 'PERF ACCEPTANCE PASS'
