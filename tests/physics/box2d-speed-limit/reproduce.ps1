param(
    [string]$Build = 'build/tests',
    [switch]$Smoke
)
$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
Set-Location (Join-Path $PSScriptRoot '../../..')
$buildDir = (Resolve-Path $Build).Path
$output = Join-Path $buildDir 'box2d-speed-limit'
New-Item -ItemType Directory -Force $output | Out-Null
$cache = Get-Content (Join-Path $buildDir 'CMakeCache.txt') -Raw
function CacheValue([string]$Key) {
    if ($cache -match "(?m)^$Key`:[^=]+=(.*)\r?$") { return $Matches[1].Trim() }
}
function DependencySource([string]$Name) {
    $override = CacheValue "FETCHCONTENT_SOURCE_DIR_$($Name.ToUpperInvariant())"
    if ($override) { return $override }
    return "$buildDir/_deps/$Name-src"
}
$box = DependencySource 'box2d'
$yaml = DependencySource 'yaml-cpp'
$cc = CacheValue 'CMAKE_C_COMPILER'
$cxx = CacheValue 'CMAKE_CXX_COMPILER'
$env:PATH = "$(Split-Path $cxx);$env:PATH"
$boxLib = "$buildDir/_deps/box2d-build/src/libbox2d.a"
& $cc -std=c17 -O2 -I "$box/include" -I "$box/src" -c "$PSScriptRoot/inspect.c" -o "$output/inspect.o"
& $cxx -std=c++23 -O2 -I "$box/include" "$PSScriptRoot/probe.cpp" "$output/inspect.o" $boxLib -o "$output/probe.exe"
& $cxx -std=c++23 -O2 -I "$box/include" -c "$PSScriptRoot/wrap.cpp" -o "$output/wrap.o"
& $cxx -std=c++23 -O2 -DFLOP_ENABLE_PHYSICS_ACCESS -DFLOP_ENABLE_EXACT_TICK_ACCESS -I src -I tests -I "$box/include" -I "$yaml/include" "$PSScriptRoot/universe.cpp" "$output/wrap.o" "$output/inspect.o" "$buildDir/src/libflop_core.a" "$buildDir/_deps/yaml-cpp-build/libyaml-cpp.a" $boxLib '-Wl,--wrap=b2CreateWorld,--wrap=b2World_Step' -o "$output/universe.exe"
& "$output/probe.exe" frame > "$output/frame.csv"
if ($Smoke) { return }

foreach ($mode in 'forces','collision','assembly','performance') {
    & "$output/probe.exe" $mode > "$output/$mode.csv"
}
python "$PSScriptRoot/suite.py" $buildDir $output
try {
    foreach ($cap in 400,1000,2000,4000,1000000) {
        $env:FLOP_PROBE_CAP = "$cap"
        $env:FLOP_PROBE_TRACE = "$output/universe-$cap.bin"
        & "$output/universe.exe" > "$output/universe-$cap.csv"
        Remove-Item Env:FLOP_PROBE_TRACE
        & "$output/flop_physics_benchmark.exe" --distributed-neighborhoods > "$output/orbital-64-$cap.csv"
        $env:FLOP_PROBE_TRACE = "$output/flight-$cap.bin"
        & "$output/flop_physics_benchmark.exe" > "$output/flight-$cap.csv"
        Remove-Item Env:FLOP_PROBE_TRACE
    }
} finally {
    Remove-Item Env:FLOP_PROBE_CAP,Env:FLOP_PROBE_TRACE -ErrorAction SilentlyContinue
}
