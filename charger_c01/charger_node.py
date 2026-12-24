"""充電機 C01 主程式 (Charger Drone Node - RPi 4B #1).

架構角色 (Device / Edge Layer)：
1. 透過 HC-SR04 量測與任務機的實體距離 (含中位數濾波)
2. 透過 BLE GATT Server 執行 Challenge-Response 近接身分驗證
3. 驗證通過且距離 <= 10cm 時鎖定 SG90 對接臂，開始逐秒轉移 EP
4. 具備邊緣安全中止 (Edge Safety Cutoff)：距離 > 12cm 立即解鎖並發送 CHARGE_ABORT
5. 透過 MQTT 回報 Telemetry/Event，並接收後台的派工/授權/重置指令
"""

import argparse
import asyncio
import json
import os
import statistics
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
    DIST_ABORT_CM,
    DIST_LOCK_CM,
    TRANSFER_EFFICIENCY,
    TRANSFER_RATE_EP_PER_SEC,
    generate_nonce,
    topic_cmd,
    topic_event,
    topic_telemetry,
    verify_hmac,
)


# ==============================================================================
# 1. 硬體抽象層 (Hardware Adapter: 支援實體 GPIO 與模擬距離/燈號模式)
# ==============================================================================
class HardwareAdapter:
    """封裝 RPi GPIO 操作，使同一套狀態機可在 --sim 或 --no-gpio 模式執行。"""

    def __init__(self, sim_gpio: bool = False) -> None:
        self.sim = sim_gpio
        self._sim_dist = 25.0
        self._is_locked: bool | None = None
        if not sim_gpio:
            from gpiozero import DistanceSensor, Servo

            self.sensor = DistanceSensor(echo=24, trigger=23, max_distance=2.0)
            self.servo = Servo(18, min_pulse_width=0.5 / 1000, max_pulse_width=2.5 / 1000)
            self._move_servo(False)
        else:
            self.sensor = None
            self.servo = None

    def _move_servo(self, locked: bool) -> None:
        """轉動 SG90 至目標角度後 detach 關閉 PWM，避免 IDLE 時持續小幅抖動。"""
        if self._is_locked is locked:
            return
        self._is_locked = locked
        if locked:
            self.servo.mid()
        else:
            self.servo.min()
        time.sleep(0.35)
        self.servo.detach()

    def read_distance_cm(self) -> float:
        """讀取距離 (cm)；實體模式取 5 次中位數以濾除超音波雜訊。"""
        if self.sim:
            return self._sim_dist
        samples = []
        for _ in range(5):
            samples.append(self.sensor.distance * 100.0)
            time.sleep(0.02)
        return round(statistics.median(samples), 2)

    def set_locked(self, locked: bool) -> None:
        """控制 SG90 對接臂鎖定/解鎖。"""
        if self.sim:
            print(f"[SIM HW] SG90 -> {'LOCKED (90 deg)' if locked else 'UNLOCKED (0 deg)'}")
            return
        self._move_servo(locked)

    def signal_abort(self) -> None:
        """異常中止：立刻解鎖 SG90。"""
        if self.sim:
            print("[SIM HW] SG90 -> UNLOCKED (ABORT)")
            return
        self._move_servo(False)

    def reset_indicators(self) -> None:
        """重置為待機狀態：解鎖 SG90。"""
        self._sim_dist = 25.0
        if self.sim:
            return
        self._move_servo(False)


# ==============================================================================
# 2. 充電機狀態機、BLE GATT Server 與 MQTT 通訊
# ==============================================================================
class ChargerNode:
    def __init__(self, broker: str, port: int, sim_gpio: bool, sim_ble: bool) -> None:
        self.node_id = "C01"
        self.ep = 500.0
        self.state = "IDLE"  # IDLE | MEET UP | WAIT_PLUG | CHARGING | ABORTED
        self.authorized_target = None
        self.authorized_tx_id = None
        self.remaining_quota = 0.0
        self.ble_verified = False
        self.power_in = False  # 由後台轉發 M01 GPIO 17 實體充電線插拔狀態
        self.sim_ble = sim_ble
        self.pure_sim_bypass = False  # 實體連線時嚴格要求 BLE + HC-SR04
        self.paused = False

        self._ble_nonce = generate_nonce()
        self._ble_status = "PENDING"

        self.hw = HardwareAdapter(sim_gpio=sim_gpio)
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"uav-{self.node_id}")
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect(broker, port, keepalive=60)
        self.client.loop_start()

        if not self.sim_ble:
            threading.Thread(target=self._start_ble_thread, daemon=True).start()

    def _start_ble_thread(self) -> None:
        """在背景執行緒啟動 BLE GATT Server。"""
        asyncio.run(self._run_ble_server())

    async def _run_ble_server(self) -> None:
        from bless import (
            BlessGATTCharacteristic,
            BlessServer,
            GATTAttributePermissions,
            GATTCharacteristicProperties,
        )

        def read_req(characteristic: BlessGATTCharacteristic, **kwargs) -> bytearray:
            uid = characteristic.uuid.lower()
            if uid == BLE_CHALLENGE_CHAR_UUID.lower():
                self._ble_nonce = generate_nonce()
                self._ble_status = "PENDING"
                print(f"[{self.node_id}] BLE Challenge Nonce -> {self._ble_nonce}")
                return bytearray(self._ble_nonce.encode("utf-8"))
            if uid == BLE_STATUS_CHAR_UUID.lower():
                return bytearray(self._ble_status.encode("utf-8"))
            return bytearray()

        def write_req(characteristic: BlessGATTCharacteristic, value: bytearray, **kwargs) -> None:
            if characteristic.uuid.lower() != BLE_RESPONSE_CHAR_UUID.lower():
                return
            text = value.decode("utf-8", errors="ignore").strip()
            try:
                node_id, sig = text.split(":", 1)
            except ValueError:
                self._ble_status = "REJECTED"
                return

            if verify_hmac(self._ble_nonce, node_id, sig) and (
                self.authorized_target is None or node_id == self.authorized_target
            ):
                self._ble_status = "VERIFIED"
                self.ble_verified = True
                print(f"[{self.node_id}] BLE Auth VERIFIED for {node_id}!")
                self._publish_event("AUTH_OK", {"verified_node": node_id})
            else:
                self._ble_status = "REJECTED"
                self.ble_verified = False
                print(f"[{self.node_id}] BLE Auth REJECTED for {node_id}!")

        loop = asyncio.get_running_loop()
        server = BlessServer(name=BLE_DEVICE_NAME, loop=loop)
        server.read_request_func = read_req
        server.write_request_func = write_req

        await server.add_new_service(BLE_SERVICE_UUID)
        await server.add_new_characteristic(
            BLE_SERVICE_UUID, BLE_CHALLENGE_CHAR_UUID, GATTCharacteristicProperties.read, None, GATTAttributePermissions.readable
        )
        await server.add_new_characteristic(
            BLE_SERVICE_UUID,
            BLE_RESPONSE_CHAR_UUID,
            GATTCharacteristicProperties.write | GATTCharacteristicProperties.write_without_response,
            None,
            GATTAttributePermissions.writeable,
        )
        await server.add_new_characteristic(
            BLE_SERVICE_UUID, BLE_STATUS_CHAR_UUID, GATTCharacteristicProperties.read, None, GATTAttributePermissions.readable
        )
        await server.start()
        print(f"[{self.node_id}] BLE GATT Server advertising as '{BLE_DEVICE_NAME}'")
        while True:
            await asyncio.sleep(1.0)

    def _on_connect(self, client, userdata, flags, reason_code, properties=None) -> None:
        print(f"[{self.node_id}] Connected to MQTT ({reason_code})")
        client.subscribe(topic_cmd(self.node_id), qos=1)

    def _on_message(self, client, userdata, msg) -> None:
        """接收後台下行控制指令並更新本地狀態或授權額度。"""
        payload = json.loads(msg.payload.decode("utf-8"))
        cmd = payload.get("cmd")
        print(f"[{self.node_id}] Recv CMD: {payload}")

        if cmd == "ASSIGN_MEET":
            self.state = "MEET UP"
            self.authorized_target = payload.get("target")
        elif cmd == "AUTHORIZE":
            self.authorized_target = payload.get("target")
            self.authorized_tx_id = payload.get("tx_id")
            self.remaining_quota = float(payload.get("max_ep", 50.0))
            if self.sim_ble:
                self.ble_verified = True
        elif cmd == "POWER_STATUS":
            self.power_in = bool(payload.get("power_in", False))
            print(f"[{self.node_id}] Updated power_in -> {self.power_in}")
        elif cmd == "STOP_CHARGE":
            self._abort("BACKEND_STOP")
        elif cmd == "CONSUME_EP":
            self.ep = round(max(0.0, self.ep - float(payload.get("ep", 0.0))), 2)
        elif cmd == "SIM_ADD_EP":
            self.ep = round(min(500.0, self.ep + float(payload.get("ep", 0.0))), 2)
        elif cmd == "SET_PURE_SIM":
            self.pure_sim_bypass = bool(payload.get("enabled", True))
        elif cmd == "SET_PAUSE":
            self.paused = bool(payload.get("paused", False))
        elif cmd == "START_CHARGING_NOW":
            if self.remaining_quota > 0 and self.state != "CHARGING":
                self.state = "CHARGING"
                self.hw.set_locked(True)
                self._publish_event("CHARGE_START", {"dist_cm": 0.0})
        elif cmd == "SIM_SET_EP":
            self.ep = round(max(0.0, float(payload.get("ep", 500.0))), 2)
        elif cmd == "SIM_SET_DIST" and self.hw.sim:
            self.hw._sim_dist = float(payload.get("dist_cm", 25.0))
        elif cmd == "SIM_RESET":
            self.ep = float(payload.get("ep", 500.0))
            self.state = "IDLE"
            self.authorized_target = None
            self.authorized_tx_id = None
            self.remaining_quota = 0.0
            self.ble_verified = False
            self.power_in = False
            self._ble_status = "PENDING"
            self.hw.reset_indicators()

    def _publish_event(self, event_type: str, extra: dict | None = None) -> None:
        """發佈關鍵交易事件至後台 (QoS 1)。"""
        data = {
            "node_id": self.node_id,
            "event": event_type,
            "tx_id": self.authorized_tx_id,
            "target": self.authorized_target,
            "ts": time.time(),
        }
        if extra:
            data.update(extra)
        self.client.publish(topic_event(self.node_id), json.dumps(data), qos=1)

    def _abort(self, reason: str) -> None:
        """執行安全中止：切斷致動器、發送 ABORT 事件並清除本次授權。"""
        if self.state in ("CHARGING", "WAIT_PLUG"):
            self.hw.signal_abort()
            self._publish_event("CHARGE_ABORT", {"reason": reason})
        self.state = "ABORTED"
        self.ble_verified = False
        self._ble_status = "PENDING"
        self.remaining_quota = 0.0

    # ==========================================================================
    # 3. 主迴圈 (1Hz 狀態轉移與 Telemetry 上報)
    # ==========================================================================
    def run(self) -> None:
        print(f"[{self.node_id}] Running loop (Ctrl+C to exit)...")
        try:
            while True:
                if self.paused:
                    time.sleep(0.5)
                    continue
                dist = self.hw.read_distance_cm()

                # --- 等待 BLE 驗證通過且距離 <= 10cm：鎖定 SG90，進入 WAIT_PLUG 或直接充電 ---
                if self.state in ("IDLE", "MEET UP", "ABORTED"):
                    if not self.pure_sim_bypass and self.ble_verified and self.remaining_quota > 0 and dist <= DIST_LOCK_CM:
                        self.hw.set_locked(True)
                        if self.power_in:
                            self.state = "CHARGING"
                            self._publish_event("CHARGE_START", {"dist_cm": dist, "power_in": True})
                        else:
                            self.state = "WAIT_PLUG"
                            print(f"[{self.node_id}] SG90 locked -> WAIT_PLUG (waiting for M01 5V VBUS)")
                            self._publish_event("WAIT_PLUG", {"dist_cm": dist})

                # --- 等待實體充電線插入 (5V VBUS)：插入才開始轉移 EP ---
                elif self.state == "WAIT_PLUG":
                    if not self.pure_sim_bypass and dist > DIST_ABORT_CM:
                        print(f"[{self.node_id}] Distance {dist} cm > {DIST_ABORT_CM} cm while waiting plug -> ABORT!")
                        self._abort("PROXIMITY_LOST")
                    elif self.power_in:
                        self.state = "CHARGING"
                        print(f"[{self.node_id}] Physical power detected -> CHARGE_START!")
                        self._publish_event("CHARGE_START", {"dist_cm": dist, "power_in": True})

                # --- 充電進行中：檢查安全距離、實體供電與剩餘額度 ---
                elif self.state == "CHARGING":
                    if not self.pure_sim_bypass and dist > DIST_ABORT_CM:
                        print(f"[{self.node_id}] Distance {dist} cm > {DIST_ABORT_CM} cm -> EDGE ABORT!")
                        self._abort("PROXIMITY_LOST")
                    elif not self.pure_sim_bypass and not self.power_in:
                        print(f"[{self.node_id}] Physical charging cable unplugged -> EDGE ABORT!")
                        self._abort("POWER_UNPLUGGED")
                    elif self.remaining_quota <= 0 or self.ep < TRANSFER_RATE_EP_PER_SEC:
                        self.hw.set_locked(False)
                        self._publish_event("CHARGE_DONE")
                        self.state = "IDLE"
                        self.authorized_target = None
                        self.ble_verified = False
                        self._ble_status = "PENDING"
                    else:
                        step_deduct = min(TRANSFER_RATE_EP_PER_SEC, self.remaining_quota)
                        step_gain = round(step_deduct * TRANSFER_EFFICIENCY, 2)
                        step_loss = round(step_deduct - step_gain, 2)
                        self.ep = round(self.ep - step_deduct, 2)
                        self.remaining_quota = round(self.remaining_quota - step_deduct, 2)
                        self._publish_event(
                            "CHARGE_TICK",
                            {
                                "deduct_ep": step_deduct,
                                "gain_ep": step_gain,
                                "loss_ep": step_loss,
                                "dist_cm": dist,
                            },
                        )

                # --- 每秒上報遙測狀態至中控台 ---
                telemetry = {
                    "node_id": self.node_id,
                    "ep": self.ep,
                    "dist_cm": dist,
                    "state": self.state,
                    "paired_node": self.authorized_target,
                    "ble_verified": self.ble_verified,
                    "power_in": self.power_in,
                    "ts": time.time(),
                }
                self.client.publish(topic_telemetry(self.node_id), json.dumps(telemetry), qos=0)
                time.sleep(1.0)
        except KeyboardInterrupt:
            print("\nShutting down C01...")
        finally:
            self.hw.set_locked(False)
            self.client.loop_stop()
            self.client.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--broker", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--sim", action="store_true", help="Pure software simulation (no GPIO & no BLE)")
    parser.add_argument("--no-gpio", action="store_true", help="Use real BLE & MQTT without GPIO wiring")
    args = parser.parse_args()
    sim_gpio = args.sim or args.no_gpio
    sim_ble = args.sim
    ChargerNode(args.broker, args.port, sim_gpio=sim_gpio, sim_ble=sim_ble).run()
