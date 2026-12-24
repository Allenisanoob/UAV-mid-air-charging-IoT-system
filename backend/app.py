"""中控後台伺服器 (Central Control Backend: FastAPI + MQTT + WebSocket + SQLite + 2D Fleet Sim).

架構角色 (Application / Cyber Layer)：
1. 訂閱實體節點 (C01 / M01) 的 Telemetry 與 Event，同步更新全域狀態與 2D 機群模擬器
2. 收到 NEED_CHARGE 時透過最佳會合點求解器計算 r*，並檢查充電機安全電量門檻
3. 透過 SQLite 帳本記錄能量守恆交易明細
4. 透過 WebSocket 即時推播狀態與 2D 場域至 Web Dashboard 與 RPi HUD
"""

import asyncio
import json
import os
import sys
import time
import uuid
from contextlib import asynccontextmanager
from dataclasses import asdict
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel
import paho.mqtt.client as mqtt

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from shared.protocol import topic_cmd
import db
from simulator import FleetSimulator, run_benchmark

# ==============================================================================
# 1. 環境設定與全域狀態快取 (Configuration & In-Memory State)
# ==============================================================================
MQTT_BROKER = os.getenv("MQTT_BROKER", "127.0.0.1")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))
STATIC_DIR = os.path.join(os.path.dirname(__file__), "static")
EXPERIMENTS_OUT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "experiments", "output"))

sim = FleetSimulator()
if os.getenv("PURE_SIM_MODE", "1").lower() in ("0", "false", "no"):
    sim.cfg.pure_sim_mode = False

state_store = {
    "nodes": {
        "C01": {"node_id": "C01", "ep": 500.0, "dist_cm": 25.0, "state": "IDLE", "ts": 0},
        "M01": {"node_id": "M01", "ep": 100.0, "state": "PATROL", "ts": 0},
    },
    "events": [],
    "active_tx": None,
}

ws_clients: set[WebSocket] = set()
mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="uav-backend")
main_loop: asyncio.AbstractEventLoop | None = None
sim_task: asyncio.Task | None = None


def push_event_log(msg: str) -> None:
    """新增一筆帶時間戳記的事件訊息至前端顯示列表 (最多保留 30 筆)。"""
    entry = {"ts": time.strftime("%H:%M:%S"), "msg": msg}
    state_store["events"].insert(0, entry)
    state_store["events"] = state_store["events"][:30]


async def broadcast_state() -> None:
    """將最新節點狀態、2D 機群模擬快照、事件日誌與交易帳本推播給所有 WebSocket 客戶端。"""
    payload = json.dumps(
        {
            "nodes": state_store["nodes"],
            "fleet": sim.snapshot(),
            "events": state_store["events"],
            "transactions": db.list_transactions(15),
            "active_tx": state_store["active_tx"],
        }
    )
    dead = []
    for ws in list(ws_clients):
        try:
            await ws.send_text(payload)
        except Exception:
            dead.append(ws)
    for ws in dead:
        ws_clients.discard(ws)


def schedule_broadcast() -> None:
    """從 MQTT 背景執行緒安全地排程 WebSocket 推播。"""
    if main_loop and main_loop.is_running():
        asyncio.run_coroutine_threadsafe(broadcast_state(), main_loop)


# ==============================================================================
# 2. MQTT 通訊回呼與最佳化調度邏輯 (MQTT Callbacks & Optimal Scheduling)
# ==============================================================================
def on_mqtt_connect(client, userdata, flags, reason_code, properties=None) -> None:
    print(f"[Backend] MQTT connected ({reason_code})")
    client.subscribe("uav/telemetry/+", qos=0)
    client.subscribe("uav/event/+", qos=1)


def on_mqtt_message(client, userdata, msg) -> None:
    """處理節點上行訊息：同步實體電量、執行最佳會合點排程與交易記帳。"""
    topic = msg.topic
    payload = json.loads(msg.payload.decode("utf-8"))

    if sim.cfg.pure_sim_mode:
        return  # 純模擬模式下完全與外部實體/腳本 MQTT 脫鉤

    # --- A. 遙測資料：同步更新前端快取與 2D 模擬器中的實體節點電量/狀態 ---
    if topic.startswith("uav/telemetry/"):
        nid = payload.get("node_id")
        if nid:
            state_store["nodes"][nid] = payload
            if nid in sim.drones:
                d = sim.drones[nid]
                # 若 C01 正在充電站補電、或正與虛擬機配對中，不讓舊遙測蓋掉模擬狀態
                if d["state"] not in ("TO_STATION", "AT_STATION"):
                    d["ep"] = float(payload.get("ep", d["ep"]))
                    if d["paired_node"] in (None, "M01", "C01"):
                        d["state"] = payload.get("state", d["state"])

    # --- B. 關鍵事件：觸發調度、記帳與狀態同步 ---
    elif topic.startswith("uav/event/"):
        ev = payload.get("event")
        nid = payload.get("node_id")
        tx_id = payload.get("tx_id")

        if ev == "NEED_CHARGE":
            # 嚴格 1 對 1：若 M01 已有配對對象則忽略重複請求
            if sim.drones["M01"]["paired_node"] is not None:
                return
            prefer = None if sim.cfg.pure_sim_mode else "C01"
            plan = sim.assign_mission_charger(nid or "M01", prefer_charger=prefer)
            for cid, sid in plan.get("redirected", []):
                push_event_log(f"{cid} 預期補電後低於安全電量 -> 拒絕接單並前往充電站 {sid}")

            if not plan.get("ok"):
                sim.drones["M01"]["state"] = "NEED_CHARGE"
                push_event_log(f"{nid} 低電量 ({payload.get('ep')} EP)，目前無空閒充電機，等待調度中")
                schedule_broadcast()
                return

            chosen_charger = plan["charger_id"]
            new_tx = f"tx_{uuid.uuid4().hex[:6]}"
            state_store["active_tx"] = new_tx

            opt_tag = "全局最佳點" if plan["reached_global_opt"] else "任務機可達範圍保底點"
            push_event_log(
                f"{nid} 低電量 ({payload.get('ep')} EP) -> 配對 {chosen_charger} 會合 ({plan['rx']}, {plan['ry']}) [{opt_tag}, 預估 {plan['t_total']}s]"
            )

            max_ep = round(sim.cfg.transfer_rate * sim.cfg.charge_duration_s, 1)
            client.publish(topic_cmd(chosen_charger), json.dumps({"cmd": "ASSIGN_MEET", "target": nid}), qos=1)
            client.publish(topic_cmd(nid), json.dumps({"cmd": "ASSIGN_MEET", "charger": chosen_charger}), qos=1)
            client.publish(
                topic_cmd(chosen_charger),
                json.dumps({"cmd": "AUTHORIZE", "target": nid, "max_ep": max_ep, "tx_id": new_tx}),
                qos=1,
            )

        elif ev == "AUTH_OK":
            vnode = payload.get("verified_node", "M01")
            push_event_log(f"BLE 挑戰-回應身分驗證通過 ({vnode})")

        elif ev == "POWER_STATUS":
            power_in = bool(payload.get("power_in", False))
            if "M01" in state_store["nodes"]:
                state_store["nodes"]["M01"]["power_in"] = power_in
            client.publish(topic_cmd("C01"), json.dumps({"cmd": "POWER_STATUS", "power_in": power_in}), qos=1)
            push_event_log(
                f"{nid} 偵測到實體充電線{'插入 (5V VBUS ON)' if power_in else '拔除 (5V VBUS OFF)'}"
            )

        elif ev == "WAIT_PLUG":
            push_event_log(
                f"近接驗證通過 (距離 {payload.get('dist_cm')} cm)，SG90 已鎖定 — 等待插上實體充電線..."
            )
            client.publish(topic_cmd(payload.get("target", "M01")), json.dumps({"cmd": "WAIT_PLUG"}), qos=1)

        elif ev == "CHARGE_START" and tx_id:
            db.start_transaction(tx_id, "C01", payload.get("target", "M01"))
            push_event_log(f"實體通電確認 (距離 {payload.get('dist_cm')} cm)，開始轉移 EP [{tx_id}]")

        elif ev == "CHARGE_TICK" and tx_id:
            db.record_tick(tx_id, payload["deduct_ep"], payload["gain_ep"], payload["loss_ep"])
            client.publish(
                topic_cmd(payload.get("target", "M01")),
                json.dumps({"cmd": "CHARGE_SYNC", "gain_ep": payload["gain_ep"]}),
                qos=1,
            )

        elif ev == "CHARGE_ABORT" and tx_id:
            reason = payload.get("reason", "ABORTED")
            db.finish_transaction(tx_id, "ABORTED", reason)
            push_event_log(f"充電異常中止 [{tx_id}]：{reason}")
            client.publish(topic_cmd("M01"), json.dumps({"cmd": "CHARGE_END"}), qos=1)
            if "M01" in sim.drones:
                sim.drones["M01"]["meet_x"] = sim.drones["M01"]["meet_y"] = sim.drones["M01"]["paired_node"] = None
            if "C01" in sim.drones:
                sim.drones["C01"]["paired_node"] = None

        elif ev == "CHARGE_DONE" and tx_id:
            db.finish_transaction(tx_id, "COMPLETED")
            push_event_log(f"充電完成 [{tx_id}]，任務機恢復巡檢")
            client.publish(topic_cmd("M01"), json.dumps({"cmd": "CHARGE_END"}), qos=1)
            if "M01" in sim.drones:
                sim.drones["M01"]["meet_x"] = sim.drones["M01"]["meet_y"] = sim.drones["M01"]["paired_node"] = None
            if "C01" in sim.drones:
                sim.drones["C01"]["paired_node"] = None

    schedule_broadcast()


# ==============================================================================
# 3. 背景 2D 機群模擬迴圈與 FastAPI 生命週期
# ==============================================================================
async def sim_loop() -> None:
    """每 0.05 秒 (20 Hz) 推進一次 2D 機群模擬並推播至前端，同步寫入 SQLite 帳本。"""
    c01_drain_buf = 0.0
    c01_gain_buf = 0.0
    m01_gain_buf = 0.0
    tx_tick_buf: dict[str, list[float]] = {}
    while True:
        await asyncio.sleep(0.05)
        try:
            if sim.cfg.paused:
                await broadcast_state()
                continue
            dt = 0.05 * max(0.1, sim.cfg.speed_multiplier)
            logs, c01_step_ep, c01_step_gain, m01_gains, m01_ends, ledger_events = sim.step(dt=dt)

            for ev in ledger_events:
                kind = ev[0]
                if kind == "START":
                    _, tx_id, cid, mid = ev
                    db.start_transaction(tx_id, cid, mid)
                    tx_tick_buf[tx_id] = [0.0, 0.0, 0.0]
                elif kind == "TICK":
                    _, tx_id, deduct, gain, loss = ev
                    buf = tx_tick_buf.setdefault(tx_id, [0.0, 0.0, 0.0])
                    buf[0] += deduct
                    buf[1] += gain
                    buf[2] += loss
                    if buf[0] >= 1.0:
                        db.record_tick(tx_id, round(buf[0], 2), round(buf[1], 2), round(buf[2], 2))
                        tx_tick_buf[tx_id] = [0.0, 0.0, 0.0]
                elif kind == "DONE":
                    _, tx_id = ev
                    buf = tx_tick_buf.pop(tx_id, None)
                    if buf and buf[0] > 0:
                        db.record_tick(tx_id, round(buf[0], 2), round(buf[1], 2), round(buf[2], 2))
                    db.finish_transaction(tx_id, "COMPLETED")

            if not sim.cfg.pure_sim_mode:
                c01_drain_buf += c01_step_ep
                c01_gain_buf += c01_step_gain
                for _, g in m01_gains:
                    m01_gain_buf += g

                if c01_drain_buf >= 0.5:
                    mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "CONSUME_EP", "ep": round(c01_drain_buf, 2)}), qos=0)
                    c01_drain_buf = 0.0
                if c01_gain_buf >= 2.0:
                    mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "SIM_ADD_EP", "ep": round(c01_gain_buf, 2)}), qos=0)
                    c01_gain_buf = 0.0
                if m01_gain_buf >= 1.5:
                    mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "CHARGE_SYNC", "gain_ep": round(m01_gain_buf, 2)}), qos=1)
                    m01_gain_buf = 0.0
                for mid in m01_ends:
                    if m01_gain_buf > 0:
                        mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "CHARGE_SYNC", "gain_ep": round(m01_gain_buf, 2)}), qos=1)
                        m01_gain_buf = 0.0
                    mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "CHARGE_END"}), qos=1)
                    push_event_log("M01 與虛擬充電機完成充電，恢復巡檢")

                if sim.drones["M01"]["state"] == "NEED_CHARGE" and sim.drones["M01"]["paired_node"] is None:
                    plan = sim.assign_mission_charger("M01", prefer_charger="C01")
                    if plan.get("ok"):
                        chosen_charger = plan["charger_id"]
                        new_tx = f"tx_{uuid.uuid4().hex[:6]}"
                        state_store["active_tx"] = new_tx
                        max_ep = round(sim.cfg.transfer_rate * sim.cfg.charge_duration_s, 1)
                        mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "ASSIGN_MEET", "target": "M01"}), qos=1)
                        mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "AUTHORIZE", "target": "M01", "max_ep": max_ep, "tx_id": new_tx}), qos=1)
                        mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "ASSIGN_MEET", "charger": chosen_charger}), qos=1)
                        push_event_log(f"M01 排程成功 -> 配對 {chosen_charger} 會合 ({plan['rx']}, {plan['ry']})")
            else:
                # 純模擬模式：直接同步模擬器裡的 C01/M01 給趨勢圖、卡片與 HUD
                state_store["nodes"]["C01"] = {
                    "node_id": "C01", "ep": round(sim.drones["C01"]["ep"], 1),
                    "dist_cm": "--", "state": sim.drones["C01"]["state"],
                    "paired_node": sim.drones["C01"]["paired_node"],
                    "station_id": sim.drones["C01"]["station_id"], "ts": time.time(),
                }
                state_store["nodes"]["M01"] = {
                    "node_id": "M01", "ep": round(sim.drones["M01"]["ep"], 1),
                    "state": sim.drones["M01"]["state"], "paired_node": sim.drones["M01"]["paired_node"], "ts": time.time(),
                }

            for msg in logs:
                push_event_log(msg)
            await broadcast_state()
        except Exception as exc:
            print(f"[Backend] sim_loop error: {exc}")


@asynccontextmanager
async def lifespan(app: FastAPI):
    global main_loop, sim_task
    main_loop = asyncio.get_running_loop()
    db.init_db()
    mqtt_client.on_connect = on_mqtt_connect
    mqtt_client.on_message = on_mqtt_message
    try:
        mqtt_client.connect(MQTT_BROKER, MQTT_PORT, keepalive=60)
        mqtt_client.loop_start()
    except Exception as exc:
        print(f"[Backend] Warning: MQTT connect failed ({exc}). Start Mosquitto first.")
    sim_task = asyncio.create_task(sim_loop())
    yield
    if sim_task:
        sim_task.cancel()
    mqtt_client.loop_stop()
    mqtt_client.disconnect()


app = FastAPI(title="UAV Mid-Air Charging Control Center", lifespan=lifespan)
app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")


# ==============================================================================
# 4. 網頁路由、模擬控制與定量分析 API
# ==============================================================================
class SimConfigUpdate(BaseModel):
    pure_sim_mode: bool | None = None
    paused: bool | None = None
    speed_multiplier: float | None = None
    safety_ep_mission: float | None = None
    safety_ep_charger: float | None = None
    mission_speed: float | None = None
    charger_speed: float | None = None
    charge_duration_s: float | None = None
    transfer_efficiency: float | None = None
    alpha_m: float | None = None
    beta_m: float | None = None
    alpha_c: float | None = None
    beta_c: float | None = None


@app.get("/")
def index():
    return FileResponse(os.path.join(STATIC_DIR, "index.html"), headers={"Cache-Control": "no-store"})


@app.get("/hud")
def hud(node: str = "C01"):
    with open(os.path.join(STATIC_DIR, "hud.html"), "r", encoding="utf-8") as f:
        html = f.read()
    if node.upper() != "C01":
        html = html.replace("/static/icon-c01.svg", "/static/icon-m01.svg")
    return HTMLResponse(html, headers={"Cache-Control": "no-store"})


@app.get("/experiments/charts.html")
def experiments_charts():
    path = os.path.join(EXPERIMENTS_OUT_DIR, "charts.html")
    if not os.path.isfile(path):
        return HTMLResponse("<h3>尚未生成定量實驗圖表，請先執行 experiments/run_experiments.py</h3>", status_code=404)
    return FileResponse(path, headers={"Cache-Control": "no-store"})


@app.get("/api/sim/config")
def get_config():
    return asdict(sim.cfg)


@app.post("/api/sim/config")
async def update_config(body: SimConfigUpdate):
    prev_pure = sim.cfg.pure_sim_mode
    for k, v in body.model_dump(exclude_none=True).items():
        setattr(sim.cfg, k, v)
    mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "SET_PURE_SIM", "enabled": sim.cfg.pure_sim_mode}), qos=1)
    mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "SET_PAUSE", "paused": sim.cfg.paused}), qos=1)
    mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "SET_PAUSE", "paused": sim.cfg.paused}), qos=1)
    m01_rate = (sim.cfg.alpha_m + sim.cfg.beta_m * sim.cfg.mission_speed) * sim.cfg.speed_multiplier
    mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "SET_DRAIN_RATE", "rate": round(m01_rate, 3)}), qos=1)

    if body.pure_sim_mode is not None and body.pure_sim_mode != prev_pure:
        await sim_reset()
        push_event_log(f"切換為{'純模擬模式 (全虛擬)' if sim.cfg.pure_sim_mode else '實體連線模式 (RPi+BLE+GPIO)'}，已自動重置")
    else:
        push_event_log(
            f"參數更新：暫停={sim.cfg.paused}, 倍速={sim.cfg.speed_multiplier}x, 安全電量={sim.cfg.safety_ep_mission}/{sim.cfg.safety_ep_charger} EP"
        )
    await broadcast_state()
    return asdict(sim.cfg)


class BenchmarkBody(BaseModel):
    ep_min: float = 10.0
    ep_max: float = 50.0
    ep_step: float = 10.0
    trials: int = 60


@app.post("/api/benchmark")
def benchmark(body: BenchmarkBody | None = None):
    """執行多參數定量對比實驗 (依指定範圍與間隔掃描不同任務機安全電量設定)。"""
    b = body or BenchmarkBody()
    return {
        "results": run_benchmark(
            sim.cfg, trials=b.trials, ep_min=b.ep_min, ep_max=b.ep_max, ep_step=b.ep_step
        )
    }


class SetEpBody(BaseModel):
    node_id: str
    ep: float


@app.post("/api/sim/set_ep")
async def sim_set_ep(body: SetEpBody):
    """除錯與演示用：即時修改指定無人機 (C01/C02/M01/M02/M03) 的電量。"""
    nid = body.node_id.upper()
    ep_val = max(0.0, float(body.ep))
    if nid in sim.drones:
        sim.drones[nid]["ep"] = ep_val
    if nid in ("C01", "M01"):
        mqtt_client.publish(topic_cmd(nid), json.dumps({"cmd": "SIM_SET_EP", "ep": ep_val}), qos=1)
    push_event_log(f"手動設定電量：{nid} -> {ep_val} EP")
    await broadcast_state()
    return {"ok": True}


@app.post("/api/sim/drain")
def sim_drain():
    mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "SIM_SET_EP", "ep": 25.0}), qos=1)
    push_event_log("手動觸發：M01 電量降至 25 EP")
    schedule_broadcast()
    return {"ok": True}


@app.post("/api/sim/dist/{dist_cm}")
def sim_dist(dist_cm: float):
    mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "SIM_SET_DIST", "dist_cm": dist_cm}), qos=1)
    push_event_log(f"模擬距離設定為 {dist_cm} cm")
    schedule_broadcast()
    return {"ok": True}


@app.post("/api/sim/power/{enabled}")
def sim_power(enabled: int):
    """除錯與無 GPIO 測試用：模擬 M01 偵測到充電線插入 (1) / 拔除 (0)。"""
    val = bool(enabled)
    mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "SIM_SET_POWER", "power_in": val}), qos=1)
    mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "POWER_STATUS", "power_in": val}), qos=1)
    push_event_log(f"模擬充電線狀態：{'插入 (5V ON)' if val else '拔除 (5V OFF)'}")
    schedule_broadcast()
    return {"ok": True}


@app.post("/api/sim/reset")
async def sim_reset():
    db.clear_transactions()
    state_store["events"].clear()
    state_store["active_tx"] = None
    sim.reset()
    state_store["nodes"]["C01"] = {"node_id": "C01", "ep": 500.0, "dist_cm": 25.0, "state": "IDLE", "ts": time.time()}
    state_store["nodes"]["M01"] = {"node_id": "M01", "ep": 100.0, "state": "PATROL", "ts": time.time()}

    mqtt_client.publish(topic_cmd("C01"), json.dumps({"cmd": "SIM_RESET", "ep": 500.0}), qos=1)
    mqtt_client.publish(topic_cmd("M01"), json.dumps({"cmd": "SIM_RESET", "ep": 100.0}), qos=1)
    push_event_log("系統已重置：清空交易紀錄並恢復初始電量與 2D 機群位置")
    await broadcast_state()
    return {"ok": True}


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    ws_clients.add(ws)
    await broadcast_state()
    try:
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        ws_clients.discard(ws)
