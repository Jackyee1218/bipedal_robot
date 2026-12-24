# Extract the firmware toolchain (ARM GCC 14.2, Pico SDK 2.1, picotool) from the teammate's MANGO X4 handoff zip
# into tools\fw_toolchain\ (not versioned, about 1.2 GB). Only needed to BUILD firmware: flashing a prebuilt .uf2
# (flash_firmware.ps1) and the host tools need none of it.
#   powershell -ExecutionPolicy Bypass -File deploy\firmware\setup_toolchain.ps1 -Zip <MANGO_X4_HANDOFF_20261117-162644.zip>
# Only the toolchain is taken from the zip; the rest of the handoff is robot v1 material (docs/decisions.md #26, #32).
param([Parameter(Mandatory = $true)][string]$Zip)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression.FileSystem
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$dest = Join-Path $root 'tools\fw_toolchain'
$prefix = 'MANGO_X4_HANDOFF/mango_feetech/.tools/'
# not used by the build: documentation, info and man pages, the 36 MB LTO dump tool
$skip = @('share/doc/', 'share/info/', 'share/man/', 'bin/arm-none-eabi-lto-dump.exe')
if (Test-Path -LiteralPath $dest) { throw "$dest already exists; delete it first to re-extract." }
$zipPath = (Resolve-Path -LiteralPath $Zip).Path
$partial = "$dest.partial"
if (Test-Path -LiteralPath $partial) { Remove-Item -LiteralPath $partial -Recurse -Force }
New-Item -ItemType Directory -Path $partial | Out-Null
$archive = [System.IO.Compression.ZipFile]::OpenRead($zipPath)
$count = 0
try {
    foreach ($e in $archive.Entries) {
        $name = $e.FullName.Replace('\', '/')
        if (-not $name.StartsWith($prefix) -or $name.EndsWith('/')) { continue }
        $rel = $name.Substring($prefix.Length)
        if ($rel.Contains('..')) { throw "unsafe path in zip: $name" }
        if (@($skip | Where-Object { $rel.StartsWith($_) }).Count -gt 0) { continue }
        $out = Join-Path $partial ($rel.Replace('/', '\'))
        $dir = Split-Path -Parent $out
        if (-not (Test-Path -LiteralPath $dir)) { New-Item -ItemType Directory -Path $dir -Force | Out-Null }
        [System.IO.Compression.ZipFileExtensions]::ExtractToFile($e, $out, $true)
        $count++
    }
} finally { $archive.Dispose() }
foreach ($f in @('bin\arm-none-eabi-gcc.exe', 'pico-sdk\pico_sdk_init.cmake', 'picotool-build\Release\picotool.exe')) {
    if (-not (Test-Path -LiteralPath (Join-Path $partial $f))) { throw "missing $f after extraction" }
}
Set-Content -LiteralPath (Join-Path $partial 'SOURCE.txt') -Encoding utf8 -Value @(
    "source: $(Split-Path -Leaf $zipPath)", "entry: $prefix", "extracted: $(Get-Date -Format 'yyyy-MM-dd HH:mm')", "files: $count")
Rename-Item -LiteralPath $partial -NewName (Split-Path -Leaf $dest)
& (Join-Path $dest 'bin\arm-none-eabi-gcc.exe') --version | Select-Object -First 1
Write-Host "[toolchain] $count files -> $dest"
