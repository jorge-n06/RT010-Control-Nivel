$ErrorActionPreference = "Stop"

$dir = Split-Path -Parent $MyInvocation.MyCommand.Path
$src = Join-Path $dir "u12_bridge.cs"
$out = Join-Path $dir "u12_bridge.exe"
$csc = "C:\Windows\Microsoft.NET\Framework\v4.0.30319\csc.exe"

if (-not (Test-Path $csc)) {
    throw "No se encontro el compilador C# 32-bit en: $csc"
}
if (-not (Test-Path $src)) {
    throw "No se encontro u12_bridge.cs en: $src"
}

& $csc /nologo /platform:x86 /optimize+ "/out:$out" "$src"
if ($LASTEXITCODE -ne 0) {
    throw "Error de compilacion en csc.exe (codigo $LASTEXITCODE)"
}

$bytes = [System.IO.File]::ReadAllBytes($out)
$peOffset = [BitConverter]::ToInt32($bytes, 0x3C)
$machine = [BitConverter]::ToUInt16($bytes, $peOffset + 4)
$arch = if ($machine -eq 0x014C) { "x86 (32-bit)" } elseif ($machine -eq 0x8664) { "x64 (64-bit)" } else { "0x$($machine.ToString('X'))" }

Write-Host "Compilacion exitosa: $out"
Write-Host "Arquitectura PE verificada: $arch ($($bytes.Length) bytes)"
