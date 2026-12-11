# Robust POST_BUILD runtime copy with retries.
# Why: right after link, Defender/indexer briefly locks files in the output dir and
# plain `cmake -E copy_directory` fails the whole build. ASCII only (PS 5.1).
param(
  [Parameter(Mandatory = $true)][string]$Src,
  [Parameter(Mandatory = $true)][string]$Dst,
  [int]$Retries = 8,
  [int]$DelayMs = 1000
)
$ErrorActionPreference = "Stop"
if (-not (Test-Path $Src)) { Write-Error "source not found: $Src"; exit 1 }
New-Item -ItemType Directory -Force $Dst | Out-Null
for ($i = 1; $i -le $Retries; $i++) {
  try {
    Copy-Item -Path (Join-Path $Src '*') -Destination $Dst -Recurse -Force -ErrorAction Stop
    Write-Output "copy_runtime OK (attempt $i)"
    exit 0
  } catch {
    Write-Output "copy_runtime attempt $i failed: $($_.Exception.Message)"
    Start-Sleep -Milliseconds $DelayMs
  }
}
Write-Error "copy_runtime FAILED after $Retries attempts"
exit 1
