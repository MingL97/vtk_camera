param([string]$Config = "Release")
$bin = Join-Path $PSScriptRoot "build\$Config"
$paths = @(
  $bin,
  "D:\software\QT5.15.2\5.15.2\msvc2019_64\bin",
  "D:\software\PCL 1.12.1\bin",
  "D:\software\PCL 1.12.1\3rdParty\Boost\lib",
  "D:\software\PCL 1.12.1\3rdParty\FLANN\bin",
  "D:\software\PCL 1.12.1\3rdParty\Qhull\bin",
  "D:\software\OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows_x64\OpenNI_2.3.0.86_202210111950_4c8f5aa4_beta6_windows\Win64-Release\sdk\libs",
  "D:\VTK\bin",
  "C:\src\vcpkg\installed\x64-windows\bin"
)
$env:PATH = ($paths -join ";") + ";" + $env:PATH
Start-Process (Join-Path $bin "rgbd_lab.exe") -WorkingDirectory $bin
