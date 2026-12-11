# One-shot env script: download/extract orbbec OpenNI_SDK v2.3.0.86 windows_x64 to vendor\openni_orbbec
# Why: PCL bundled OpenNI2 Redist lacks Orbbec device plugins -> Astra not enumerable (docs/02 7b).
# Idempotent. Keep this file ASCII-only: Windows PowerShell 5.1 misparses BOM-less UTF-8.
$ErrorActionPreference = "Stop"
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
$root = Split-Path $PSScriptRoot -Parent
$vendor = Join-Path $root "vendor"
$zip = Join-Path $vendor "OpenNI_orbbec_win.zip"
$dst = Join-Path $vendor "openni_orbbec"
New-Item -ItemType Directory -Force $vendor | Out-Null

$need = -not (Test-Path $zip) -or ((Get-Item $zip).Length -lt 100MB)
if ($need) {
  $url = "https://github.com/orbbec/OpenNI_SDK/releases/download/v2.3.0.86-beat6/OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows_x64.zip"
  Write-Output "Downloading OpenNI SDK (~115MB)..."
  try { Start-BitsTransfer -Source $url -Destination $zip }
  catch { Write-Output "BITS failed ($_), fallback Invoke-WebRequest"; Invoke-WebRequest $url -OutFile $zip -UseBasicParsing }
}
Write-Output ("Downloaded {0}MB" -f [math]::Round((Get-Item $zip).Length/1MB,1))

Write-Output "Extracting to $dst ..."
Expand-Archive $zip -DestinationPath $dst -Force

Write-Output "=== top level ==="
Get-ChildItem $dst | Select-Object -Expand Name
Write-Output "=== key files ==="
foreach ($pat in @("OpenNI2.dll", "OpenNI2.lib", "OpenNI.h")) {
  Get-ChildItem $dst -Recurse -Filter $pat -ErrorAction SilentlyContinue | Select-Object -First 6 |
    ForEach-Object { $_.FullName.Replace($dst, ".") }
}
Write-Output "=== plugins (expect Orbbec/Onnx/Sens dlls here) ==="
$pl = Get-ChildItem $dst -Recurse -Directory | Where-Object Name -eq "Plugins" | Select-Object -First 1
if ($pl) { Get-ChildItem $pl.FullName | Select-Object -Expand Name } else { Write-Output "NO Plugins dir found - send output for analysis" }
Write-Output "DONE"
