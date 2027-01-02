# Local only. No connection to robotd or the servo bus.
$ErrorActionPreference = 'Stop'
Push-Location (Split-Path $PSScriptRoot)
try {
    $env:PYTHONPATH = (Resolve-Path ../microduck_heuristic/.venv/Lib/site-packages).Path
    $py = (Resolve-Path sim/.venv/Scripts/python.exe).Path
    & $py -B -m fusion_manual.capture
    if ($LASTEXITCODE) {throw "Reference export failed"}
    Copy-Item ../microduck_deploy/out/share-q12-readonly/native_walk.c local/manual-board/q12.c
    wsl.exe -e bash -c 'set -eu; cd local/manual-board; for n in walk sit q12; do ~/.cache/microduck-first-trial-69/ziglang/zig cc -target x86_64-windows-gnu -O2 -ffp-contract=off -shared "$n.c" -o "$n.dll"; done; for n in walk sit; do ~/.cache/microduck-first-trial-69/bin/crosscc -O2 -ffp-contract=off -fPIC -shared -Wl,-Bsymbolic,-z,defs "$n.c" -lm -o "$n.so"; done'
    if ($LASTEXITCODE) {throw "Cross-build failed"}
    & $py -B -m fusion_manual.zig_compare
    if ($LASTEXITCODE) {throw "Comparison failed"}
    & $py -B -m fusion_manual.capture --zig
    if ($LASTEXITCODE) {throw "Replay export failed"}
    & $py -B fusion_manual/audit.py --zig
    if ($LASTEXITCODE) {throw "Audit failed"}
} finally {
    Pop-Location
}
