# 一鍵啟動「完整實體模式」（筆電後台 + 兩台 RPi 真實 GPIO / BLE / MQTT + 自動 SSH 登入 + 螢幕 HUD）
param(
    [string]$C01Ip       = "10.66.99.142",
    [string]$C01User     = "pi",
    [string]$C01Password = "pi",

    [string]$M01Ip       = "10.66.99.93",
    [string]$M01User     = "pi",
    [string]$M01Password = "pi",

    [string]$BrokerIp    = ""
)

$Root      = $PSScriptRoot
$Py        = Join-Path $Root ".venv\Scripts\python.exe"
$Mosquitto = "C:\Program Files\mosquitto\mosquitto.exe"

if (-not (Test-Path $Py)) {
    Write-Error "找不到虛擬環境 Python：$Py，請先建立 .venv。"
    exit 1
}

# ------------------------------------------------------------------------------
# 1. 自動偵測筆電在熱點網段的 IP（優先尋找與 C01 同網段）
# ------------------------------------------------------------------------------
if ([string]::IsNullOrWhiteSpace($BrokerIp)) {
    $prefix = ($C01Ip.Split('.')[0..2] -join '.') + "."
    $detected = Get-NetIPAddress -AddressFamily IPv4 |
        Where-Object { $_.IPAddress -like "$prefix*" } |
        Select-Object -First 1 -ExpandProperty IPAddress

    if (-not $detected) {
        $detected = Get-NetIPAddress -AddressFamily IPv4 |
            Where-Object { $_.IPAddress -ne "127.0.0.1" -and $_.PrefixOrigin -ne "WellKnown" } |
            Select-Object -First 1 -ExpandProperty IPAddress
    }
    $BrokerIp = $detected
}

# ------------------------------------------------------------------------------
# 2. 建立各自獨立的 SSH_ASKPASS 暫存檔（支援分別設定 C01 / M01 密碼）
# ------------------------------------------------------------------------------
$C01AskPass = Join-Path $env:TEMP "uav_askpass_c01.cmd"
$M01AskPass = Join-Path $env:TEMP "uav_askpass_m01.cmd"
Set-Content -Path $C01AskPass -Value "@echo off`r`necho $C01Password" -Encoding ASCII
Set-Content -Path $M01AskPass -Value "@echo off`r`necho $M01Password" -Encoding ASCII

Write-Host "使用設定 (完整實體模式) -> Broker(筆電): $BrokerIp" -ForegroundColor Yellow
Write-Host "                          C01: $C01User@$C01Ip | M01: $M01User@$M01Ip" -ForegroundColor Yellow

# ------------------------------------------------------------------------------
# 3. 啟動筆電端：Mosquitto MQTT Broker 與 FastAPI Backend
# ------------------------------------------------------------------------------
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

# ------------------------------------------------------------------------------
# 4. 透過 SSH 自動登入並啟動 C01 / M01（開啟全螢幕 HUD + 真實 GPIO）
# ------------------------------------------------------------------------------
Write-Host "3/4 透過 SSH 自動登入並啟動 C01 (真實 GPIO + BLE + 螢幕 HUD)..." -ForegroundColor Cyan
$c01Hud = "http://${BrokerIp}:8000/hud?node=C01"
$c01BrowserCmd = @(
    "pkill -x chromium || pkill -x chromium-browser || true;"
    "DISPLAY=:0 WAYLAND_DISPLAY=wayland-0 XDG_RUNTIME_DIR=/run/user/1000"
    "nohup `$(command -v chromium-browser || command -v chromium)"
    "--kiosk $c01Hud >/dev/null 2>&1 &"
) -join " "
$c01RemoteCmd = @(
    "cd ~/uav-project"
    "source .venv/bin/activate"
    "($c01BrowserCmd)"
    "python charger_c01/charger_node.py --broker $BrokerIp"
) -join " && "
$c01PsCmd = @(
    "`$Host.UI.RawUI.WindowTitle = '3. RPi C01 (LIVE GPIO)'"
    "`$env:SSH_ASKPASS = '$C01AskPass'"
    "`$env:SSH_ASKPASS_REQUIRE = 'force'"
    "ssh -t -o StrictHostKeyChecking=accept-new $C01User@$C01Ip '$c01RemoteCmd'"
) -join "; "
Start-Process powershell -ArgumentList "-NoExit", "-Command", $c01PsCmd

Write-Host "4/4 透過 SSH 自動登入並啟動 M01 (真實 BLE + 螢幕 HUD)..." -ForegroundColor Cyan
$m01Hud = "http://${BrokerIp}:8000/hud?node=M01"
$m01BrowserCmd = @(
    "pkill -x chromium || pkill -x chromium-browser || true;"
    "DISPLAY=:0 WAYLAND_DISPLAY=wayland-0 XDG_RUNTIME_DIR=/run/user/1000"
    "nohup `$(command -v chromium-browser || command -v chromium)"
    "--kiosk $m01Hud >/dev/null 2>&1 &"
) -join " "
$m01RemoteCmd = @(
    "cd ~/uav-project"
    "source .venv/bin/activate"
    "($m01BrowserCmd)"
    "python mission_m01/mission_node.py --broker $BrokerIp"
) -join " && "
$m01PsCmd = @(
    "`$Host.UI.RawUI.WindowTitle = '4. RPi M01 (LIVE)'"
    "`$env:SSH_ASKPASS = '$M01AskPass'"
    "`$env:SSH_ASKPASS_REQUIRE = 'force'"
    "ssh -t -o StrictHostKeyChecking=accept-new $M01User@$M01Ip '$m01RemoteCmd'"
) -join "; "
Start-Process powershell -ArgumentList "-NoExit", "-Command", $m01PsCmd

# ------------------------------------------------------------------------------
# 5. 開啟筆電端 Web Dashboard
# ------------------------------------------------------------------------------
Write-Host "正在開啟 Dashboard (http://localhost:8000)..." -ForegroundColor Green
Start-Sleep -Seconds 1
Start-Process "http://localhost:8000"
