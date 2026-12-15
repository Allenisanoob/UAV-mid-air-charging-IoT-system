"""任務機 M01 主程式 (Mission Drone Node - RPi 4B #2).

架構角色 (Device / Edge Layer)：
1. 模擬巡檢任務的每秒飛行耗電 (1.5 EP/sec)
2. 電量低於門檻 (40 EP) 時自動上報 NEED_CHARGE 請求補能
3. 進入 MEET UP 時透過 BLE GATT Client 向 C01 進行 Challenge-Response 身分驗證
4. 接收後台派工、充電同步 (CHARGE_SYNC) 與重置指令 (SIM_RESET)
5. 狀態與電量直接透過機載螢幕 HUD 顯示 (無需外接 LED)
"""

import argparse
import asyncio
import json
import os
import sys
import threading
import time
import paho.mqtt.client as mqtt

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from shared.protocol import (
    BLE_CHALLENGE_CHAR_UUID,
    BLE_DEVICE_NAME,
    BLE_RESPONSE_CHAR_UUID,
    BLE_SERVICE_UUID,
    BLE_STATUS_CHAR_UUID,
    compute_hmac,
    topic_cmd,
    topic_event,
    topic_telemetry,
)

# ==============================================================================
# 1. 飛行耗電與警示門檻參數 (Flight Consumption & Thresholds)
# ==============================================================================
LOW_EP_THRESHOLD = 40.0
FLIGHT_DRAIN_PER_SEC = 1.5


# ==============================================================================
# 2. 任務機狀態機、BLE GATT Client 與 MQTT 通訊
# ==============================================================================
class MissionNode:
    def __init__(self, broker: str, port: int, sim_ble: bool) -> None:
        self.node_id = "M01"
        self.ep = 100.0
        self.max_ep = 100.0
        self.state = "PATROL"  # PATROL | NEED_CHARGE | MEET UP | CHARGING
        self.paired_node = None
        self.need_sent = False
        self.sim_ble = sim_ble
        self._ble_auth_running = False
        self.paused = False
        self.drain_per_sec = FLIGHT_DRAIN_PER_SEC

        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"uav-{self.node_id}")
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect(broker, port, keepalive=60)
        self.client.loop_start()

    def _trigger_ble_auth(self) -> None:
        """進入 MEET UP 時在背景執行緒啟動 BLE 挑戰-回應驗證。"""
        if self.sim_ble or self._ble_auth_running:
            return
        self._ble_auth_running = True
        threading.Thread(target=lambda: asyncio.run(self._ble_auth_loop()), daemon=True).start()

    async def _ble_auth_loop(self) -> None:
        from bleak import BleakClient, BleakScanner

        try:
            while self.state == "MEET UP":
                try:
                    print(f"[{self.node_id}] BLE scanning for '{BLE_DEVICE_NAME}'...")
                    device = await BleakScanner.find_device_by_filter(
                        lambda d, ad: (d.name or "") == BLE_DEVICE_NAME
                        or BLE_SERVICE_UUID.lower() in [u.lower() for u in (ad.service_uuids or [])],
                        timeout=6.0,
                    )
                    if not device:
                        await asyncio.sleep(1.5)
                        continue

                    async with BleakClient(device) as ble:
                        nonce = (await ble.read_gatt_char(BLE_CHALLENGE_CHAR_UUID)).decode("utf-8")
                        sig = compute_hmac(nonce, self.node_id)
                        await ble.write_gatt_char(
                            BLE_RESPONSE_CHAR_UUID, f"{self.node_id}:{sig}".encode("utf-8"), response=True
                        )
                        status = (await ble.read_gatt_char(BLE_STATUS_CHAR_UUID)).decode("utf-8")
                        print(f"[{self.node_id}] BLE Auth Result -> {status}")
                        if status == "VERIFIED":
                            break
                except Exception as exc:
                    print(f"[{self.node_id}] BLE retry ({exc})")
                    await asyncio.sleep(1.5)
        finally:
            self._ble_auth_running = False

    def _on_connect(self, client, userdata, flags, reason_code, properties=None) -> None:
        print(f"[{self.node_id}] Connected to MQTT ({reason_code})")
        client.subscribe(topic_cmd(self.node_id), qos=1)

    def _on_message(self, client, userdata, msg) -> None:
        """處理後台下發的會合指派、電量同步與重置指令。"""
        payload = json.loads(msg.payload.decode("utf-8"))
        cmd = payload.get("cmd")
        print(f"[{self.node_id}] Recv CMD: {payload}")
        if cmd == "ASSIGN_MEET":
            self.state = "MEET UP"
            self.paired_node = payload.get("charger", "C01")
            self._trigger_ble_auth()
        elif cmd == "CHARGE_SYNC":
            gain = float(payload.get("gain_ep", 0.0))
            self.ep = round(min(self.max_ep, self.ep + gain), 2)
            self.state = "CHARGING"
        elif cmd == "CHARGE_END":
            self.state = "PATROL"
            self.paired_node = None
            self.need_sent = False
        elif cmd == "SIM_SET_EP":
            self.ep = float(payload.get("ep", 25.0))
            self.need_sent = False
        elif cmd == "SET_PAUSE":
            self.paused = bool(payload.get("paused", False))
        elif cmd == "SET_DRAIN_RATE":
            self.drain_per_sec = max(0.0, float(payload.get("rate", FLIGHT_DRAIN_PER_SEC)))
        elif cmd == "SIM_RESET":
            self.ep = float(payload.get("ep", 100.0))
            self.state = "PATROL"
            self.paired_node = None
            self.need_sent = False

    # ==========================================================================
    # 3. 主迴圈 (1Hz 耗電模擬、需求觸發與 Telemetry 上報)
    # ==========================================================================
    def run(self) -> None:
        print(f"[{self.node_id}] Running loop (Ctrl+C to exit)...")
        try:
            while True:
                if self.paused:
                    time.sleep(0.5)
                    continue
                if self.state == "PATROL" and self.ep > 0:
                    self.ep = round(max(0.0, self.ep - self.drain_per_sec), 2)

                if self.ep < LOW_EP_THRESHOLD and not self.need_sent and self.state == "PATROL":
                    self.state = "NEED_CHARGE"
                    self.need_sent = True
                    self.client.publish(
                        topic_event(self.node_id),
                        json.dumps({"node_id": self.node_id, "event": "NEED_CHARGE", "ep": self.ep, "ts": time.time()}),
                        qos=1,
                    )

                telemetry = {
                    "node_id": self.node_id,
                    "ep": self.ep,
                    "state": self.state,
                    "paired_node": self.paired_node,
                    "ts": time.time(),
                }
                self.client.publish(topic_telemetry(self.node_id), json.dumps(telemetry), qos=0)
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("\nShutting down M01...")
        finally:
            self.client.loop_stop()
            self.client.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--broker", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--sim", action="store_true", help="Pure software simulation (no BLE)")
    parser.add_argument("--no-gpio", action="store_true", help="Use real BLE & MQTT (kept for CLI compatibility)")
    args = parser.parse_args()
    MissionNode(args.broker, args.port, sim_ble=args.sim).run()
