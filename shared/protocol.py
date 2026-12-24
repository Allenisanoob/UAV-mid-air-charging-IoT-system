"""共用協定與安全工具模組 (Shared Protocol & Security Helpers).

本模組統一定義：
1. BLE Challenge-Response 身分驗證所需的共用金鑰與 HMAC 函式
2. 超音波測距的鎖定/中止遲滯門檻 (Hysteresis)
3. Energy Points (EP) 轉移速率與傳輸效率
4. MQTT Telemetry / Event / Command 的標準化 Topic 命名
"""

import hashlib
import hmac
import os

# ==============================================================================
# 1. 安全驗證與物理參數常數 (Security & Physical Thresholds)
# ==============================================================================
# BLE 雙向挑戰-回應 (Challenge-Response) 共用金鑰
SHARED_SECRET = b"ntuee-iot-uav-charging-2026"

# 距離判斷門檻 (公分)：採遲滯設計 (10cm 鎖定 / 12cm 中止) 以防止臨界點抖動
DIST_LOCK_CM = 10.0
DIST_ABORT_CM = 12.0

# M01 實體充電線插拔偵測腳位 (5V VBUS 經 1kΩ+2kΩ 分壓後接入，避開螢幕 Pin 3–6)
PLUG_DETECT_GPIO = 17  # Pin 11

# 能量點數 (EP) 轉移參數：充電機每秒輸出 5 EP，任務機實收 90%，10% 記為傳輸損耗
TRANSFER_RATE_EP_PER_SEC = 5.0
TRANSFER_EFFICIENCY = 0.90

# BLE GATT 服務與特徵值 UUID (名稱須 <= 8 字元以符合 31-byte BLE 廣播封包長度上限)
BLE_DEVICE_NAME = "UAV-C01"
BLE_SERVICE_UUID = "12345678-1234-5678-1234-56789abcdef0"
BLE_CHALLENGE_CHAR_UUID = "12345678-1234-5678-1234-56789abcdef1"  # Read: 取得 Nonce
BLE_RESPONSE_CHAR_UUID = "12345678-1234-5678-1234-56789abcdef2"   # Write: 回傳 node_id:hmac
BLE_STATUS_CHAR_UUID = "12345678-1234-5678-1234-56789abcdef3"     # Read: 取得驗證結果


# ==============================================================================
# 2. MQTT Topic 產生器 (Topic Builders)
# ==============================================================================
def topic_telemetry(node_id: str) -> str:
    """上行遙測 Topic (QoS 0, 1Hz)：回報電量、距離與目前狀態。"""
    return f"uav/telemetry/{node_id}"


def topic_event(node_id: str) -> str:
    """上行關鍵事件 Topic (QoS 1)：回報 NEED_CHARGE、CHARGE_START/TICK/ABORT/DONE。"""
    return f"uav/event/{node_id}"


def topic_cmd(node_id: str) -> str:
    """下行控制指令 Topic (QoS 1)：接收後台派工、授權、停止或重置指令。"""
    return f"uav/cmd/{node_id}"


# ==============================================================================
# 3. BLE Challenge-Response 驗證工具 (Cryptographic Helpers)
# ==============================================================================
def generate_nonce(length: int = 8) -> str:
    """產生隨機一次性挑戰碼 (Nonce)，防止重放攻擊。"""
    return os.urandom(length).hex()


def compute_hmac(nonce: str, node_id: str) -> str:
    """以共用金鑰計算 (Nonce + 節點編號) 的 HMAC-SHA256 簽章摘要。"""
    msg = f"{nonce}:{node_id}".encode("utf-8")
    return hmac.new(SHARED_SECRET, msg, hashlib.sha256).hexdigest()[:16]


def verify_hmac(nonce: str, node_id: str, response: str) -> bool:
    """以常數時間比對驗證回應簽章是否合法。"""
    expected = compute_hmac(nonce, node_id)
    return hmac.compare_digest(expected, response)
