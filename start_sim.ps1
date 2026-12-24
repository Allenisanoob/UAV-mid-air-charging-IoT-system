# 一鍵啟動本機純軟體模擬環境 (Mosquitto + Backend + C01/M01 --sim + 雙機 HUD 獨立視窗)
$Root      = $PSScriptRoot
$Py        = Join-Path $Root ".venv\Scripts\python.exe"
$Mosquitto = "C:\Program Files\mosquitto\mosquitto.exe"

if (-not (Test-Path $Py)) {
    Write-Error "找不到虛擬環境 Python：$Py，請先建立 .venv。"
    exit 1
}

Write-Host "1/4 啟動 Mosquitto MQTT Broker..." -ForegroundColor Cyan
$brokerPsCmd = @(
    "cd '$Root'"
    "`$Host.UI.RawUI.WindowTitle = '1. Mosquitto Broker'"
    "& '$Mosquitto' -c backend\mosquitto.conf -v"
) -join "; "
Start-Process powershell -ArgumentList "-NoExit", "-Command", $brokerPsCmd
Start-Sleep -Seconds 1

Write-Host "2/4 啟動 FastAPI 中控後台..." -ForegroundColor Cyan
$backendPsCmd = @(
    "cd '$Root\backend'"
    "`$Host.UI.RawUI.WindowTitle = '2. Backend (FastAPI)'"
    "& '$Py' -m uvicorn app:app --host 0.0.0.0 --port 8000"
) -join "; "
Start-Process powershell -ArgumentList "-NoExit", "-Command", $backendPsCmd
Start-Sleep -Seconds 2

Write-Host "3/4 啟動充電機 C01 (--sim)..." -ForegroundColor Cyan
$c01PsCmd = @(
    "cd '$Root'"
    "`$Host.UI.RawUI.WindowTitle = '3. Charger C01 (--sim)'"
    "& '$Py' charger_c01\charger_node.py --sim"
) -join "; "
Start-Process powershell -ArgumentList "-NoExit", "-Command", $c01PsCmd

Write-Host "4/4 啟動任務機 M01 (--sim)..." -ForegroundColor Cyan
$m01PsCmd = @(
    "cd '$Root'"
    "`$Host.UI.RawUI.WindowTitle = '4. Mission M01 (--sim)'"
    "& '$Py' mission_m01\mission_node.py --sim"
) -join "; "
Start-Process powershell -ArgumentList "-NoExit", "-Command", $m01PsCmd

Write-Host "正在開啟 Dashboard 與雙機 HUD 視窗..." -ForegroundColor Green
Start-Sleep -Seconds 1
Start-Process "http://localhost:8000"

$browserExe = @(
    "$env:ProgramFiles\Google\Chrome\Application\chrome.exe",
    "${env:ProgramFiles(x86)}\Google\Chrome\Application\chrome.exe",
    "$env:LOCALAPPDATA\Google\Chrome\Application\chrome.exe"
) | Where-Object { Test-Path $_ } | Select-Object -First 1

$c01HudUrl = "http://localhost:8000/hud?node=C01"
$m01HudUrl = "http://localhost:8000/hud?node=M01"

if ($browserExe) {
    $c01Profile = Join-Path $env:TEMP "uav_hud_c01"
    $m01Profile = Join-Path $env:TEMP "uav_hud_m01"
    Start-Process $browserExe -ArgumentList "--app=$c01HudUrl", "--user-data-dir=$c01Profile", "--no-first-run", "--no-default-browser-check", "--window-size=440,290", "--window-position=40,380"
    Start-Process $browserExe -ArgumentList "--app=$m01HudUrl", "--user-data-dir=$m01Profile", "--no-first-run", "--no-default-browser-check", "--window-size=440,290", "--window-position=500,380"
} else {
    Start-Process $c01HudUrl
    Start-Process $m01HudUrl
}
