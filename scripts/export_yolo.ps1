# One-shot: finish python env + export yolov8n-seg.onnx into models/
# ASCII only. Idempotent.
$ErrorActionPreference = "Continue"
$root = Split-Path $PSScriptRoot -Parent
$py = Join-Path $root ".venv_yolo\Scripts\python.exe"
$whl = Join-Path $root ".venv_yolo\ultralytics.whl"

Write-Output "== 1/4 torchvision (pytorch cpu index) =="
& $py -m pip install --no-warn-script-location --ignore-requires-python torchvision --index-url https://download.pytorch.org/whl/cpu 2>&1 | Select-Object -Last 2

Write-Output "== 2/4 ultralytics (local wheel, no deps) =="
# pip 校验 wheel 文件名格式，必须用原始文件名保存
$j = Invoke-RestMethod "https://pypi.org/pypi/ultralytics/json" -TimeoutSec 30
$whlEntry = $j.urls | Where-Object { $_.filename -match '\.whl$' } | Select-Object -First 1
$good = Join-Path $root ".venv_yolo\$($whlEntry.filename)"
if (-not (Test-Path $good)) { Invoke-WebRequest $whlEntry.url -OutFile $good -UseBasicParsing -TimeoutSec 120 }
& $py -m pip install --no-warn-script-location --ignore-requires-python --no-deps $good 2>&1 | Select-Object -Last 1

Write-Output "== 3/4 deps (aliyun mirror) =="
& $py -m pip install --no-warn-script-location --retries 4 --timeout 60 --ignore-requires-python -i https://mirrors.aliyun.com/pypi/simple matplotlib pandas pyyaml requests scipy tqdm psutil py-cpuinfo onnx opencv-python 2>&1 | Select-Object -Last 2

Write-Output "== 4/4 export onnx =="
New-Item -ItemType Directory -Force (Join-Path $root "models") | Out-Null
$code = @"
from ultralytics import YOLO
import shutil, os
m = YOLO('yolov8n-seg.pt')
f = m.export(format='onnx', imgsz=640, simplify=False, opset=12)
print('EXPORTED:', f)
dst = os.path.join(r'$root', 'models', 'yolov8n-seg.onnx')
shutil.copy(str(f), dst)
print('PLACED:', dst, os.path.getsize(dst))
"@
$codeFile = Join-Path $root ".venv_yolo\export.py"
Set-Content -Path $codeFile -Value $code -Encoding ASCII
Push-Location (Join-Path $root "models")
& $py $codeFile
$rc = $LASTEXITCODE
Pop-Location
if ($rc -eq 0 -and (Test-Path (Join-Path $root "models\yolov8n-seg.onnx"))) {
  Write-Output "ALL DONE: models/yolov8n-seg.onnx ready"
} else {
  Write-Output "EXPORT FAILED rc=$rc"
}
