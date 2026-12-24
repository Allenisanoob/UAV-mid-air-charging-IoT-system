# 無人機空中充電系統 (UAV Mid-Air Charging IoT System) — Beta

臺大電機系「物聯網導論」Final Project 操作手冊與專案說明。

### 核心功能亮點
* **雙節點邊緣控制（Dual RPi 4B）**：充電機 `C01` 與任務機 `M01` 透過 Wi-Fi 連接 MQTT，並配備雙機全螢幕機載 HUD。
* **雙因子近接認證與邊緣保護**：整合真實 **BLE GATT Challenge-Response (HMAC)** 身分驗證與 **HC-SR04 超音波測距 (`<= 10 cm`)**；通過後鎖定 **SG90 對接臂** 開始轉移電量，距離超標 (`> 12 cm`) 立即解鎖中止。
* **能量守恆帳本（EP Ledger）**：FastAPI + SQLite 精確記錄充電機扣除、任務機實收與傳輸損耗，確保帳務一致與防重複扣款。
* **2D 機群模擬與定量分析**：支援 20 Hz 2D 巡檢與最佳會合點排程（含速差、線性時間/距離耗電、充電機安全電量門檻與固定充電站），並可自訂安全電量範圍執行多參數定量對比。

---

## 專案目錄結構

- `plan.md`：11 天衝刺排程與 8 階段 Demo 檢核表
- `start_sim.ps1`：一鍵本機純軟體模擬（無需 RPi）
- `start_no_gpio.ps1`：一鍵 RPi 無 GPIO 實測（真實 BLE + MQTT + 螢幕 HUD，自動 SSH 登入）
- `start_live.ps1`：一鍵完整實體模式（真實 GPIO / HC-SR04 / SG90 + BLE + MQTT + 螢幕 HUD，自動 SSH 登入）
- `shared/protocol.py`：MQTT Topic、BLE UUID、HMAC 驗證與物理門檻常數
- `charger_c01/`：充電機節點（RPi 4B #1 + HC-SR04 + SG90）
- `mission_m01/`：任務機節點（RPi 4B #2 + 5V 實體插線偵測 + 螢幕 HUD）
- `backend/`：筆電中控台（Mosquitto 設定 + FastAPI + SQLite + Dashboard / HUD）

---

## 一、 一鍵測試腳本

在專案根目錄 `c:\Users\tho13\Desktop\IoT\Final-Project` 打開 PowerShell 執行：

1. **本機純軟體模擬**（筆電獨立測試，不用開 RPi）：
   ```powershell
   .\start_sim.ps1
   ```
2. **RPi 無 GPIO 實測**（不接超音波/馬達，實測兩台 RPi 真實 BLE + MQTT + 螢幕 HUD）：
   ```powershell
   .\start_no_gpio.ps1
   ```
3. **完整實體模式**（接上 HC-SR04 與 SG90 後，現場 Demo 使用）：
   ```powershell
   .\start_live.ps1
   ```
   *(註：`start_no_gpio.ps1` 與 `start_live.ps1` 皆支援在最上方 `param(...)` 自訂 `C01`/`M01` 的 IP 與帳號，並使用 SSH 金鑰免密碼登入。)*

---

## 二、 筆電端指令

### 1. 查詢筆電在熱點中的 IP
```powershell
ipconfig
```
*(記下與 RPi 同網段的 IPv4，例如 `10.66.99.96`，以下以 `<筆電IP>` 表示。)*

### 2. 啟動 Mosquitto MQTT Broker（視窗 1）
```powershell
& "C:\Program Files\mosquitto\mosquitto.exe" -c backend\mosquitto.conf -v
```
> 若遇到筆電與 RPi 連到不同 Broker 的狀況，請用**系統管理員 PowerShell** 關閉預設 Windows 服務：
> ```powershell
> Stop-Service mosquitto; Set-Service mosquitto -StartupType Manual
> ```

### 3. 啟動 FastAPI 中控後台（視窗 2）
```powershell
.\.venv\Scripts\Activate.ps1
cd backend
uvicorn app:app --host 0.0.0.0 --port 8000
```
* **主控儀表板**：`http://localhost:8000`

### 4. 防火牆設定（僅第一次需執行，系統管理員 PowerShell）
```powershell
New-NetFirewallRule -DisplayName "Mosquitto MQTT 1883" -Direction Inbound -Protocol TCP -LocalPort 1883 -Action Allow
New-NetFirewallRule -DisplayName "UAV Backend 8000" -Direction Inbound -Protocol TCP -LocalPort 8000 -Action Allow
```

---

## 三、 RPi 端指令

> **目前 IP 備忘**（若熱點重新分配 IP，可在 RPi 終端機輸入 `hostname -I` 確認）：
> * **充電機 C01**：`10.149.240.142`
> * **任務機 M01**：`10.149.240.93`

### 0. 首次設定 SSH 金鑰免密碼登入（只需做一次，PowerShell）
```powershell
# 1) 若電腦還沒建過金鑰，先產生一組（一路按 Enter 即可）
ssh-keygen -t ed25519

# 2) 把公鑰分別放進 C01 與 M01（各輸入最後一次密碼 pi 即可永久免密登入）
Get-Content $HOME\.ssh\id_ed25519.pub | ssh pi@10.149.240.142 "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
Get-Content $HOME\.ssh\id_ed25519.pub | ssh pi@10.149.240.93 "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
```

### 1. 從筆電同步最新程式碼到 RPi（PowerShell）
```powershell
# 傳送到 C01
scp -r shared charger_c01 pi@10.149.240.142:~/uav-project/

# 傳送到 M01
scp -r shared mission_m01 pi@10.149.240.93:~/uav-project/
```

### 2. SSH 遠端登入兩台 RPi
```powershell
ssh pi@10.149.240.142   # 登入 C01
ssh pi@10.149.240.93    # 登入 M01
```

### 3. 啟動節點主程式（先進入環境）
兩台登入後先執行：
```bash
cd ~/uav-project && source .venv/bin/activate
```

* **完整實體模式**（接上 HC-SR04 / SG90 後使用）：
  ```bash
  # 在 C01 執行
  python charger_c01/charger_node.py --broker <筆電IP>

  # 在 M01 執行
  python mission_m01/mission_node.py --broker <筆電IP>
  ```

* **無 GPIO 測試模式**（未接超音波/馬達時，測試真實 BLE + MQTT）：
  * 可直接在筆電一鍵啟動全部 4 個視窗（會自動透過 SSH 金鑰登入並開啟雙機螢幕 HUD，IP 或帳號有變動可於腳本上方參數調整）：
    ```powershell
    .\start_no_gpio.ps1
    ```
  * 或手動分別執行：
  ```bash
  # 在 C01 執行
  python charger_c01/charger_node.py --broker <筆電IP> --no-gpio

  # 在 M01 執行
  python mission_m01/mission_node.py --broker <筆電IP> --no-gpio
  ```

### 4. 機載螢幕 HUD 網址（在 RPi 瀏覽器開啟後按 `F11` 全螢幕）
* **C01 螢幕**：`http://<筆電IP>:8000/hud?node=C01`
* **M01 螢幕**：`http://<筆電IP>:8000/hud?node=M01`

---

## 四、 單項除錯與硬體單測指令

### 藍牙被系統鎖住時（`org.bluez.Error.Failed`）
```bash
sudo rfkill unblock bluetooth
sudo systemctl restart bluetooth
sudo bluetoothctl power on
```

### 獨立 BLE 挑戰-回應單測
```bash
# C01
python charger_c01/test_ble_server.py

# M01
python mission_m01/test_ble_client.py          # 合法金鑰 -> VERIFIED
python mission_m01/test_ble_client.py --fake   # 偽造金鑰 -> REJECTED
```

### 硬體 GPIO 單測
```bash
python charger_c01/test_hardware.py   # C01: 測試 SG90 轉動與 HC-SR04 超音波測距
```

---

## 五、 硬體接線（避開螢幕已佔用的 Pin 3, 4, 5, 6）

> **針腳方向**：將 RPi 橫放、USB 孔朝右，最左上角是 **Pin 2 (`5V`)**，左下角是 **Pin 1 (`3.3V`)**；上排為偶數（2, 4, 6...），下排為奇數（1, 3, 5...）。  
> **共用原則**：兩台 RPi 的 **Pin 3, 4, 5, 6** 皆已被螢幕佔用，以下接線全部避開這四根腳位；RPi GPIO 耐壓上限為 **3.3V**，所有 **5V 訊號**都必須經過 `1kΩ + 2kΩ` 分壓。

### 充電機 C01（RPi 4B #1）接線表

* **麵包板電源匯流排**：
  * **RPi Pin 2 (`5V`)** → 麵包板紅色 **`+` 排**
  * **RPi Pin 9 (`GND`)** → 麵包板藍色 **`-` 排**

| 元件 | 元件腳位 | 接法說明 | 對應 RPi 針腳 / 麵包板 |
| :--- | :--- | :--- | :--- |
| **HC-SR04** | `VCC` | 接進 5V 共用排 | **麵包板 `+` 排** (源自 **Pin 2**) |
| | `GND` | 接進 GND 共用排 | **麵包板 `-` 排** (源自 **Pin 9**) |
| | `TRIG` | 直連 | **Pin 16** (`GPIO 23`) |
| | `ECHO` | ⚠️ **經 5V→3.3V 分壓**<br>`ECHO` → `1kΩ` → **節點** → `2kΩ` → **GND** | **節點 → Pin 18 (`GPIO 24`)**<br>**`2kΩ` 另一端 → Pin 20 (`GND`)** |
| **SG90 馬達** | `紅線` (中間) | 接進 5V 共用排（切勿與棕線接反） | **麵包板 `+` 排** (源自 **Pin 2**) |
| | `棕線` | 接進 GND 共用排 | **麵包板 `-` 排** (源自 **Pin 9**) |
| | `橘線` | 直連 PWM 訊號 | **Pin 12** (`GPIO 18`) |

### 任務機 M01（RPi 4B #2）接線表（實體充電線插拔偵測）

> **供電架構**：M01 主機維持獨立電源供電（避免 LiitoKala Lii-402 不支援邊充邊放造成重開機）；C01 行動電源第二輸出孔經 **Micro-USB 線**插進 Lii-402 充電座，在距離 Micro-USB 頭約 **10–15 cm** 處剝開外皮分接紅/黑線。

| 來源 | 訊號 / 線色 | 接法說明 | 對應 M01 針腳 |
| :--- | :--- | :--- | :--- |
| **Micro-USB 充電線** | `紅線 (+5V VBUS)` | ⚠️ **經 5V→3.3V 分壓（約 3.33V）**<br>`紅線` → `1kΩ` → **節點** → `2kΩ` → **GND** | **節點 → Pin 11 (`GPIO 17`)** |
| **Micro-USB 充電線** | `黑線 (GND)` | 直連（與 C01 行動電源共地，必須接） | **Pin 14 (`GND`)**（與 `2kΩ` 另一端共用） |
| **Micro-USB 充電線** | `白線 / 綠線 (D-/D+)` | 不用接，保持絕緣 | — |

> **軟體依賴提醒**：M01 若首次使用實體插拔偵測，請在 M01 的 `.venv` 內執行：
> ```bash
> pip install gpiozero lgpio
> ```
> 接線完成後，建議先用三用電表量測 `1kΩ` 與 `2kΩ` 中間節點電壓（**插電約 `3.3V` / 未插電 `0V`**），確認無誤再插上 **Pin 11 (`GPIO 17`)**。
