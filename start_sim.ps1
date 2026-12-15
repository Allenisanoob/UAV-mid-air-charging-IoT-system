# 一鍵啟動本機純軟體模擬環境 (Mosquitto + Backend + C01 --sim + M01 --sim)
$Root = $PSScriptRoot
$Py = Join-Path $Root ".venv\Scripts\python.exe"
$Mosquitto = "C:\Program Files\mosquitto\mosquitto.exe"

if (-not (Test-Path $Py)) {
    Write-Error "找不到虛擬環境 Python：$Py，請先建立 .venv。"
    exit 1
}

Write-Host "1/4 啟動 Mosquitto MQTT Broker..." -ForegroundColor Cyan
Start-Process powershell -ArgumentList "-NoExit", "-Command", "cd '$Root'; `$Host.UI.RawUI.WindowTitle='1. Mosquitto Broker'; & '$Mosquitto' -c backend\mosquitto.conf -v"
Start-Sleep -Seconds 1

Write-Host "2/4 啟動 FastAPI 中控後台..." -ForegroundColor Cyan
Start-Process powershell -ArgumentList "-NoExit", "-Command", "cd '$Root\backend'; `$Host.UI.RawUI.WindowTitle='2. Backend (FastAPI)'; & '$Py' -m uvicorn app:app --host 0.0.0.0 --port 8000"
Start-Sleep -Seconds 2

Write-Host "3/4 啟動充電機 C01 (--sim)..." -ForegroundColor Cyan
Start-Process powershell -ArgumentList "-NoExit", "-Command", "cd '$Root'; `$Host.UI.RawUI.WindowTitle='3. Charger C01 (--sim)'; & '$Py' charger_c01\charger_node.py --sim"

Write-Host "4/4 啟動任務機 M01 (--sim)..." -ForegroundColor Cyan
Start-Process powershell -ArgumentList "-NoExit", "-Command", "cd '$Root'; `$Host.UI.RawUI.WindowTitle='4. Mission M01 (--sim)'; & '$Py' mission_m01\mission_node.py --sim"

Write-Host "正在開啟 Dashboard (http://localhost:8000)..." -ForegroundColor Green
Start-Sleep -Seconds 1
Start-Process "http://localhost:8000"
