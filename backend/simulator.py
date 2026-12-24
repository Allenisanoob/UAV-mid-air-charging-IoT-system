"""2D 機群模擬、最佳會合點求解器與多參數定量分析模組.

核心演算法：
1. 線性耗電模型：E(t, d) = alpha * t + beta * d（時間與距離的線性組合）
2. 考慮重量造成的速差 (v_m != v_c) 與固定充電時間 T_charge，求解最小任務總時間會合點 r*
3. 強制檢查任務機可達範圍（飛不到全局最佳點時，退回任務機可達圓內最佳點由充電機配合）
4. 固定充電站 (無限電量) 與充電機安全電量門檻：不足時拒絕接單並前往充電站補電
5. 多參數 Benchmark：掃描不同安全電量下的平均時間延長率、單位距離耗電與最佳會合可達率
"""

from dataclasses import asdict, dataclass
import math
import random
import uuid
from typing import Any


# ==============================================================================
# 1. 可調模擬參數 (Configurable Parameters)
# ==============================================================================
@dataclass
class SimConfig:
    pure_sim_mode: bool = True        # 純模擬開關：開啟時 C01/M01 免近接認證即可充電
    paused: bool = False              # 模擬暫停開關
    speed_multiplier: float = 1.0     # 模擬倍速 (0.5x / 1x / 2x / 4x)
    safety_ep_mission: float = 25.0   # 任務機安全電量閾值 (EP)
    safety_ep_charger: float = 120.0  # 充電機安全電量閾值 (EP)
    mission_speed: float = 8.0        # 任務機速度 v_m (m/s)
    charger_speed: float = 5.0        # 充電機速度 v_c (m/s)
    charge_duration_s: float = 10.0   # 固定充電時間 T_charge (s)
    transfer_rate: float = 5.0        # 充電機輸出速率 (EP/s)
    transfer_efficiency: float = 0.90 # 傳輸效率 eta
    alpha_m: float = 0.2              # 任務機時間耗電係數 (EP/s)
    beta_m: float = 0.18              # 任務機距離耗電係數 (EP/m)
    alpha_c: float = 0.3              # 充電機時間耗電係數 (EP/s)
    beta_c: float = 0.25              # 充電機距離耗電係數 (EP/m)
    station_charge_rate: float = 30.0 # 固定充電站補電速率 (EP/s)


MAP_SIZE = 100.0  # 100m x 100m 模擬場域

STATIONS = [
    {"id": "S1", "x": 12.0, "y": 15.0},
    {"id": "S2", "x": 88.0, "y": 85.0},
    {"id": "S3", "x": 15.0, "y": 85.0},
]


def _dist(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(bx - ax, by - ay)


def _energy(alpha: float, beta: float, t: float, d: float) -> float:
    return alpha * t + beta * d


# ==============================================================================
# 2. 最佳會合點求解器 (Rendezvous Optimizer with Speed & Energy Constraints)
# ==============================================================================
def solve_rendezvous(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    ec_now: float,
    cfg: SimConfig,
    map_size: float = MAP_SIZE,
) -> dict[str, Any]:
    """求解最佳會合點 r*，回傳可行性、會合座標、總時間與是否達全局最佳點。"""
    t_charge = cfg.charge_duration_s
    e_transfer = cfg.transfer_rate * t_charge
    e_gain = e_transfer * cfg.transfer_efficiency

    def eval_point(rx: float, ry: float) -> dict[str, Any]:
        dm = _dist(pm[0], pm[1], rx, ry)
        dc = _dist(pc[0], pc[1], rx, ry)
        dafter = _dist(rx, ry, pdest[0], pdest[1])

        tm = dm / cfg.mission_speed
        tc = dc / cfg.charger_speed
        t_meet = max(tm, tc)
        t_after = dafter / cfg.mission_speed
        t_total = t_meet + t_charge + t_after

        # 含等待時間的線性耗電 + 充電期間充電機懸停耗電
        em_to_meet = _energy(cfg.alpha_m, cfg.beta_m, t_meet, dm)
        ec_to_meet = _energy(cfg.alpha_c, cfg.beta_c, t_meet, dc)
        ec_hover_chg = cfg.alpha_c * t_charge
        em_after = _energy(cfg.alpha_m, cfg.beta_m, t_after, dafter)

        m_arrive_ep = em_now - em_to_meet
        m_end_ep = m_arrive_ep + e_gain - em_after
        c_end_ep = ec_now - ec_to_meet - ec_hover_chg - e_transfer

        return {
            "rx": round(rx, 2),
            "ry": round(ry, 2),
            "t_total": t_total,
            "t_meet": t_meet,
            "m_arrive_ep": m_arrive_ep,
            "m_end_ep": m_end_ep,
            "c_end_ep": c_end_ep,
            "em_total": em_to_meet + em_after,
            "ec_used": ec_to_meet + ec_hover_chg + e_transfer,
            "ec_hover_chg": ec_hover_chg,
            "dm_detour": dm + dafter,
            "dc": dc,
        }

    # 建構候選網格 (涵蓋三點包絡框並做細化)
    xs = [pm[0], pdest[0], pc[0]]
    ys = [pm[1], pdest[1], pc[1]]
    min_x, max_x = max(2.0, min(xs) - 5.0), min(map_size - 2.0, max(xs) + 5.0)
    min_y, max_y = max(2.0, min(ys) - 5.0), min(map_size - 2.0, max(ys) + 5.0)

    candidates = []
    steps = 17
    for i in range(steps):
        rx = min_x + (max_x - min_x) * i / (steps - 1)
        for j in range(steps):
            ry = min_y + (max_y - min_y) * j / (steps - 1)
            candidates.append(eval_point(rx, ry))
    # 額外加入任務機當前位置，保證極端情況有保底點
    candidates.append(eval_point(pm[0], pm[1]))

    global_best = min(candidates, key=lambda c: c["t_total"])

    # 1) 理想可行點：任務機飛得到、充完 >= safety_ep_mission、充電機 >= safety_ep_charger
    ideal = [
        c for c in candidates
        if c["m_arrive_ep"] >= 0.0
        and c["m_end_ep"] >= cfg.safety_ep_mission
        and c["c_end_ep"] >= cfg.safety_ep_charger
    ]
    # 2) 次佳保底：任務機飛得到 (>=0) 且充電機 >= safety_ep_charger
    fallback = [
        c for c in candidates
        if c["m_arrive_ep"] >= 0.0 and c["c_end_ep"] >= cfg.safety_ep_charger
    ]
    # 3) 緊急救援保底：只要充電機電量足夠，即使任務機已近乎沒電，仍派充電機直飛救援
    charger_ok = [c for c in candidates if c["c_end_ep"] >= cfg.safety_ep_charger]

    if not charger_ok:
        # 該充電機電量不足以安全支撐本次任務，應去充電站
        return {"feasible": False, "charger_low": True, "global_best": global_best, "miss_reason": "CHARGER_LOW"}

    if ideal:
        chosen = min(ideal, key=lambda c: c["t_total"])
    elif fallback:
        chosen = min(fallback, key=lambda c: c["t_total"])
    else:
        chosen = max(charger_ok, key=lambda c: c["m_arrive_ep"])
    tol = max(8.0, 0.08 * map_size)
    reached_global = _dist(chosen["rx"], chosen["ry"], global_best["rx"], global_best["ry"]) <= tol
    if reached_global:
        miss_reason = "NONE"
    elif global_best["m_arrive_ep"] < 0.0:
        miss_reason = "ARRIVE_LOW"
    elif global_best["m_end_ep"] < cfg.safety_ep_mission:
        miss_reason = "END_SAFE_LOW"
    elif global_best["c_end_ep"] < cfg.safety_ep_charger:
        miss_reason = "CHARGER_LOW"
    else:
        miss_reason = "OTHER"
    return {
        "feasible": True,
        "charger_low": False,
        "chosen": chosen,
        "global_best": global_best,
        "reached_global_opt": reached_global,
        "miss_reason": miss_reason,
    }


def _clamp_map(x: float, y: float, map_size: float) -> tuple[float, float]:
    return max(2.0, min(map_size - 2.0, x)), max(2.0, min(map_size - 2.0, y))


def solve_rendezvous_geometric(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    ec_now: float,
    cfg: SimConfig,
    map_size: float = MAP_SIZE,
) -> dict[str, Any]:
    """幾何最佳化求解器：阿波羅尼斯圓 + 橢圓切點 (1D 黃金分割) + 提前剪枝 1D 安全邊界。"""
    t_charge = cfg.charge_duration_s
    e_transfer = cfg.transfer_rate * t_charge
    e_gain = e_transfer * cfg.transfer_efficiency

    def eval_point(rx: float, ry: float) -> dict[str, Any]:
        dm = _dist(pm[0], pm[1], rx, ry)
        dc = _dist(pc[0], pc[1], rx, ry)
        dafter = _dist(rx, ry, pdest[0], pdest[1])
        tm = dm / cfg.mission_speed
        tc = dc / cfg.charger_speed
        t_meet = max(tm, tc)
        t_after = dafter / cfg.mission_speed
        # 落地等充前提：任務機僅計自身飛行時間 tm 的時間耗損 (零等待耗損)
        em_to_meet = _energy(cfg.alpha_m, cfg.beta_m, tm, dm)
        ec_to_meet = _energy(cfg.alpha_c, cfg.beta_c, t_meet, dc)
        ec_hover_chg = cfg.alpha_c * t_charge
        em_after = _energy(cfg.alpha_m, cfg.beta_m, t_after, dafter)
        m_arrive_ep = em_now - em_to_meet
        m_end_ep = m_arrive_ep + e_gain - em_after
        c_end_ep = ec_now - ec_to_meet - ec_hover_chg - e_transfer
        return {
            "rx": round(rx, 2),
            "ry": round(ry, 2),
            "t_total": t_meet + t_charge + t_after,
            "t_meet": t_meet,
            "m_arrive_ep": m_arrive_ep,
            "m_end_ep": m_end_ep,
            "c_end_ep": c_end_ep,
            "em_total": em_to_meet + em_after,
            "ec_used": ec_to_meet + ec_hover_chg + e_transfer,
            "ec_hover_chg": ec_hover_chg,
            "dm_detour": dm + dafter,
            "dc": dc,
        }

    mx, my = pm
    gx, gy = pdest
    cx, cy = pc
    dx, dy = gx - mx, gy - my
    seg_len2 = dx * dx + dy * dy
    k = cfg.charger_speed / cfg.mission_speed

    # 1) 無約束全局最小時間點 P*
    if abs(1.0 - k) < 1e-9:
        midx, midy = 0.5 * (mx + cx), 0.5 * (my + cy)
        nx, ny = cx - mx, cy - my
        dm_side = (mx - midx) * nx + (my - midy) * ny
        dg_side = (gx - midx) * nx + (gy - midy) * ny
        if dg_side >= 0.0:
            denom_s = dg_side - dm_side
            s = max(0.0, min(1.0, (-dm_side / denom_s) if abs(denom_s) > 1e-9 else 0.0))
            gx_opt, gy_opt = mx + s * dx, my + s * dy
        else:
            n2 = nx * nx + ny * ny
            if n2 < 1e-9:
                gx_opt, gy_opt = mx, my
            else:
                dg = dg_side / n2
                gx_r, gy_r = gx - 2.0 * dg * nx, gy - 2.0 * dg * ny
                denom_r = (gx_r - mx) * nx + (gy_r - my) * ny
                s = max(0.0, min(1.0, (-dm_side / denom_r) if abs(denom_r) > 1e-9 else 0.5))
                gx_opt, gy_opt = mx + s * (gx_r - mx), my + s * (gy_r - my)
    else:
        denom = 1.0 - k * k
        ox = (cx - k * k * mx) / denom
        oy = (cy - k * k * my) / denom
        r_apo = k * _dist(mx, my, cx, cy) / abs(denom)
        found_case1 = False
        if r_apo < 1e-9:
            gx_opt, gy_opt = ox, oy
            found_case1 = True
        elif seg_len2 > 1e-12:
            fx, fy = mx - ox, my - oy
            b = 2.0 * (fx * dx + fy * dy)
            c_q = fx * fx + fy * fy - r_apo * r_apo
            disc = b * b - 4.0 * seg_len2 * c_q
            if disc >= 0.0:
                sd = math.sqrt(disc)
                lo = max(0.0, (-b - sd) / (2.0 * seg_len2))
                hi = min(1.0, (-b + sd) / (2.0 * seg_len2))
                if lo <= hi:
                    gx_opt, gy_opt = mx + lo * dx, my + lo * dy
                    found_case1 = True
        if not found_case1:
            def obj(theta: float) -> float:
                px = ox + r_apo * math.cos(theta)
                py = oy + r_apo * math.sin(theta)
                return _dist(mx, my, px, py) + _dist(gx, gy, px, py)

            step = (2.0 * math.pi) / 72.0
            best_th, best_val = 0.0, float("inf")
            for i in range(72):
                th = i * step
                val = obj(th)
                if val < best_val:
                    best_val, best_th = val, th
            phi_g = (math.sqrt(5.0) - 1.0) / 2.0
            left, right = best_th - step, best_th + step
            c_th = right - phi_g * (right - left)
            d_th = left + phi_g * (right - left)
            fc, fd = obj(c_th), obj(d_th)
            for _ in range(40):
                if fc < fd:
                    right, d_th, fd = d_th, c_th, fc
                    c_th = right - phi_g * (right - left)
                    fc = obj(c_th)
                else:
                    left, c_th, fc = c_th, d_th, fd
                    d_th = left + phi_g * (right - left)
                    fd = obj(d_th)
            th_star = 0.5 * (left + right)
            gx_opt, gy_opt = ox + r_apo * math.cos(th_star), oy + r_apo * math.sin(th_star)

    gx_opt, gy_opt = _clamp_map(gx_opt, gy_opt, map_size)
    global_best = eval_point(gx_opt, gy_opt)
    if (
        global_best["m_arrive_ep"] >= 0.0
        and global_best["m_end_ep"] >= cfg.safety_ep_mission
        and global_best["c_end_ep"] >= cfg.safety_ep_charger
    ):
        return {
            "feasible": True,
            "charger_low": False,
            "chosen": global_best,
            "global_best": global_best,
            "reached_global_opt": True,
            "miss_reason": "NONE",
        }

    # 2) 電量受限：提前剪枝 1D 三曲線邊界採樣
    km = cfg.alpha_m / cfg.mission_speed + cfg.beta_m
    r_m_max = max(0.0, em_now / km)
    two_a = (em_now + e_gain - cfg.safety_ep_mission) / km
    d_mg = _dist(mx, my, gx, gy)
    candidates = [global_best]

    if abs(1.0 - k) >= 1e-9:
        denom = 1.0 - k * k
        ox = (cx - k * k * mx) / denom
        oy = (cy - k * k * my) / denom
        r_apo = k * _dist(mx, my, cx, cy) / abs(denom)
        apo_pts = []
        for i in range(72):
            th = (2.0 * math.pi * i) / 72.0
            ax, ay = _clamp_map(ox + r_apo * math.cos(th), oy + r_apo * math.sin(th), map_size)
            if _dist(mx, my, ax, ay) <= r_m_max + 1e-6 and _dist(mx, my, ax, ay) + _dist(gx, gy, ax, ay) <= two_a + 1e-6:
                apo_pts.append((ax, ay))
        for ax, ay in apo_pts:
            candidates.append(eval_point(ax, ay))

    ideal = [
        c for c in candidates
        if c["m_arrive_ep"] >= 0.0 and c["m_end_ep"] >= cfg.safety_ep_mission and c["c_end_ep"] >= cfg.safety_ep_charger
    ]
    if not ideal and two_a >= d_mg and r_m_max > 0.5:
        a_axis = two_a * 0.5
        c_focus = d_mg * 0.5
        b_axis = math.sqrt(max(0.0, a_axis * a_axis - c_focus * c_focus))
        mid_x, mid_y = 0.5 * (mx + gx), 0.5 * (my + gy)
        phi = math.atan2(gy - my, gx - mx)
        cp, sp = math.cos(phi), math.sin(phi)
        for i in range(72):
            th = (2.0 * math.pi * i) / 72.0
            lx, ly = a_axis * math.cos(th), b_axis * math.sin(th)
            ex, ey = _clamp_map(mid_x + lx * cp - ly * sp, mid_y + lx * sp + ly * cp, map_size)
            if _dist(mx, my, ex, ey) <= r_m_max + 1e-6:
                candidates.append(eval_point(ex, ey))
            rx, ry = _clamp_map(mx + r_m_max * math.cos(th), my + r_m_max * math.sin(th), map_size)
            if _dist(mx, my, rx, ry) + _dist(gx, gy, rx, ry) <= two_a + 1e-6:
                candidates.append(eval_point(rx, ry))
        ideal = [
            c for c in candidates
            if c["m_arrive_ep"] >= 0.0 and c["m_end_ep"] >= cfg.safety_ep_mission and c["c_end_ep"] >= cfg.safety_ep_charger
        ]

    if not ideal:
        candidates.append(eval_point(mx, my))
        if r_m_max > 0.5:
            for i in range(72):
                th = (2.0 * math.pi * i) / 72.0
                rx, ry = _clamp_map(mx + r_m_max * math.cos(th), my + r_m_max * math.sin(th), map_size)
                candidates.append(eval_point(rx, ry))

    fallback = [c for c in candidates if c["m_arrive_ep"] >= 0.0 and c["c_end_ep"] >= cfg.safety_ep_charger]
    charger_ok = [c for c in candidates if c["c_end_ep"] >= cfg.safety_ep_charger]
    if not charger_ok:
        return {"feasible": False, "charger_low": True, "global_best": global_best, "miss_reason": "CHARGER_LOW"}
    if ideal:
        chosen = min(ideal, key=lambda c: c["t_total"])
    elif fallback:
        chosen = min(fallback, key=lambda c: c["t_total"])
    else:
        chosen = max(charger_ok, key=lambda c: c["m_arrive_ep"])

    tol = max(8.0, 0.08 * map_size)
    reached_global = _dist(chosen["rx"], chosen["ry"], global_best["rx"], global_best["ry"]) <= tol
    if reached_global:
        miss_reason = "NONE"
    elif global_best["m_arrive_ep"] < 0.0:
        miss_reason = "ARRIVE_LOW"
    elif global_best["m_end_ep"] < cfg.safety_ep_mission:
        miss_reason = "END_SAFE_LOW"
    elif global_best["c_end_ep"] < cfg.safety_ep_charger:
        miss_reason = "CHARGER_LOW"
    else:
        miss_reason = "OTHER"
    return {
        "feasible": True,
        "charger_low": False,
        "chosen": chosen,
        "global_best": global_best,
        "reached_global_opt": reached_global,
        "miss_reason": miss_reason,
    }


def should_request_charge(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    em_now: float,
    cfg: SimConfig,
) -> tuple[bool, float, float]:
    """開工前預判：不充電直飛結束時是否 < safety_ep_mission。回傳 (need_charge, e_direct, e_end)."""
    d_direct = _dist(pm[0], pm[1], pdest[0], pdest[1])
    t_direct = d_direct / cfg.mission_speed
    e_direct = _energy(cfg.alpha_m, cfg.beta_m, t_direct, d_direct)
    e_end = em_now - e_direct
    return (e_end < cfg.safety_ep_mission), e_direct, e_end


# ==============================================================================
# 3. 2D 機群即時模擬器 (Live 2D Fleet Simulator)
# ==============================================================================
class FleetSimulator:
    """管理所有無人機 (M01/M02/M03 與 C01/C02) 與固定充電站 (S1-S3) 的 2D 移動。"""

    def __init__(self) -> None:
        self.cfg = SimConfig()
        self.drones: dict[str, dict[str, Any]] = {}
        self.reset()

    def reset(self) -> None:
        self.drones = {
            "C01": {
                "id": "C01", "role": "charger", "is_physical": True,
                "x": 25.0, "y": 25.0, "ep": 500.0, "max_ep": 500.0,
                "state": "IDLE", "target_x": 25.0, "target_y": 25.0,
                "paired_node": None, "station_id": None,
            },
            "C02": {
                "id": "C02", "role": "charger", "is_physical": False,
                "x": 78.0, "y": 72.0, "ep": 500.0, "max_ep": 500.0,
                "state": "IDLE", "target_x": 78.0, "target_y": 72.0,
                "paired_node": None, "station_id": None,
            },
            "M01": {
                "id": "M01", "role": "mission", "is_physical": True,
                "x": 35.0, "y": 60.0, "ep": 100.0, "max_ep": 100.0,
                "state": "PATROL", "dest_x": 75.0, "dest_y": 40.0,
                "meet_x": None, "meet_y": None, "paired_node": None,
            },
            "M02": {
                "id": "M02", "role": "mission", "is_physical": False,
                "x": 60.0, "y": 20.0, "ep": 100.0, "max_ep": 100.0,
                "state": "PATROL", "dest_x": 20.0, "dest_y": 75.0,
                "meet_x": None, "meet_y": None, "paired_node": None, "charge_timer": 0.0,
            },
            "M03": {
                "id": "M03", "role": "mission", "is_physical": False,
                "x": 80.0, "y": 50.0, "ep": 100.0, "max_ep": 100.0,
                "state": "PATROL", "dest_x": 30.0, "dest_y": 25.0,
                "meet_x": None, "meet_y": None, "paired_node": None, "charge_timer": 0.0,
            },
        }

    def _move_towards(self, d: dict[str, Any], tx: float, ty: float, speed: float, dt: float) -> float:
        dist = _dist(d["x"], d["y"], tx, ty)
        step = speed * dt
        if dist <= step or dist < 1e-6:
            d["x"], d["y"] = tx, ty
            return dist
        ratio = step / dist
        d["x"] += (tx - d["x"]) * ratio
        d["y"] += (ty - d["y"]) * ratio
        return step

    def _nearest_station(self, x: float, y: float) -> dict[str, Any]:
        return min(STATIONS, key=lambda s: _dist(x, y, s["x"], s["y"]))

    def assign_mission_charger(self, mission_id: str, prefer_charger: str | None = None) -> dict[str, Any]:
        """嚴格 1 對 1 配對：不讓多台 M 配到同一台 C，也不讓多台 C 配到同一台 M。"""
        m = self.drones[mission_id]
        if m["paired_node"] is not None or m["state"] in ("MEET UP", "CHARGING"):
            return {"ok": False, "redirected": []}

        pm = (m["x"], m["y"])
        pdest = (m["dest_x"], m["dest_y"])

        best_plan = None
        best_cid = None
        redirected_to_station = []

        # 收集目前已被佔用的充電機
        busy_chargers = {
            d["paired_node"] for d in self.drones.values()
            if d["role"] == "mission" and d["paired_node"] is not None
        }

        if not self.cfg.pure_sim_mode:
            # 實體連線模式 (Live)：M01 只配 C01，其他虛擬任務機只配 C02，保證現場 Demo 秒速配對
            charger_ids = ["C01"] if mission_id == "M01" else ["C02"]
        else:
            charger_ids = [prefer_charger] if prefer_charger else ["C01", "C02"]
        for cid in charger_ids:
            c = self.drones.get(cid)
            if not c or c["state"] != "IDLE" or c["paired_node"] is not None or cid in busy_chargers:
                continue

            res = solve_rendezvous_geometric(pm, pdest, (c["x"], c["y"]), m["ep"], c["ep"], self.cfg)
            if res["feasible"]:
                if best_plan is None or res["chosen"]["t_total"] < best_plan["chosen"]["t_total"]:
                    best_plan = res
                    best_cid = cid
            elif res.get("charger_low") and c["state"] == "IDLE":
                # 充電機電量不足以安全接單 -> 派去最近固定充電站補電
                st = self._nearest_station(c["x"], c["y"])
                c["state"] = "TO_STATION"
                c["station_id"] = st["id"]
                c["target_x"], c["target_y"] = st["x"], st["y"]
                redirected_to_station.append((cid, st["id"]))

        if best_plan and best_cid:
            ch = best_plan["chosen"]
            m["meet_x"], m["meet_y"] = ch["rx"], ch["ry"]
            m["paired_node"] = best_cid
            m["state"] = "MEET UP"

            c = self.drones[best_cid]
            c["target_x"], c["target_y"] = ch["rx"], ch["ry"]
            c["paired_node"] = mission_id
            c["state"] = "MEET UP"
            return {
                "ok": True,
                "charger_id": best_cid,
                "rx": ch["rx"],
                "ry": ch["ry"],
                "t_total": round(ch["t_total"], 1),
                "reached_global_opt": best_plan["reached_global_opt"],
                "redirected": redirected_to_station,
            }

        return {"ok": False, "redirected": redirected_to_station}

    def _is_phys(self, drone: dict[str, Any]) -> bool:
        """純模擬模式開啟時，將所有無人機 (含 C01/M01) 視為純後台模擬，與外部腳本脫鉤。"""
        return bool(drone["is_physical"]) and not self.cfg.pure_sim_mode

    def step(self, dt: float = 0.05) -> tuple[list[str], float, float, list[tuple[str, float]], list[str], list[tuple]]:
        """推進 2D 場域模擬，回傳 (事件日誌, C01耗電, C01充電站補電, M01虛擬充電同步, M01虛擬充電結束, 帳本事件)."""
        logs: list[str] = []
        c01_flight_ep = 0.0
        c01_station_gain_ep = 0.0
        m01_sync_gains: list[tuple[str, float]] = []
        m01_charge_ends: list[str] = []
        ledger_events: list[tuple] = []

        # --- 更新充電機位置與充電站補電 ---
        for cid in ("C01", "C02"):
            c = self.drones[cid]
            c_phys = self._is_phys(c)
            if c["state"] == "MEET UP":
                moved = self._move_towards(c, c["target_x"], c["target_y"], self.cfg.charger_speed, dt)
                used = _energy(self.cfg.alpha_c, self.cfg.beta_c, dt, moved)
                if c_phys:
                    c01_flight_ep += used
                else:
                    c["ep"] = max(0.0, c["ep"] - used)
            elif c["state"] == "TO_STATION":
                moved = self._move_towards(c, c["target_x"], c["target_y"], self.cfg.charger_speed, dt)
                used = _energy(self.cfg.alpha_c, self.cfg.beta_c, dt, moved)
                if c_phys:
                    c01_flight_ep += used
                else:
                    c["ep"] = max(0.0, c["ep"] - used)
                if _dist(c["x"], c["y"], c["target_x"], c["target_y"]) < 1.0:
                    c["state"] = "AT_STATION"
                    logs.append(f"{cid} 抵達固定充電站 {c['station_id']} 開始快速補電")
            elif c["state"] == "AT_STATION":
                gain_step = min(c["max_ep"] - c["ep"], self.cfg.station_charge_rate * dt)
                c["ep"] = min(c["max_ep"], c["ep"] + gain_step)
                if c_phys:
                    c01_station_gain_ep += gain_step
                if c["ep"] >= c["max_ep"] - 0.1:
                    c["ep"] = c["max_ep"]
                    c["state"] = "IDLE"
                    c["station_id"] = None
                    logs.append(f"{cid} 在充電站補滿 500 EP，恢復待命")
            elif c["state"] == "IDLE":
                # 待機懸停仍有被動時間耗電 (alpha_c * dt)
                passive = self.cfg.alpha_c * dt
                if c_phys:
                    c01_flight_ep += passive
                else:
                    c["ep"] = max(0.0, c["ep"] - passive)
                if c["ep"] < self.cfg.safety_ep_charger and c["paired_node"] is None:
                    st = self._nearest_station(c["x"], c["y"])
                    c["state"] = "TO_STATION"
                    c["station_id"] = st["id"]
                    c["target_x"], c["target_y"] = st["x"], st["y"]
                    logs.append(f"{cid} 電量低於安全門檻，主動前往充電站 {st['id']}")

        # --- 更新任務機位置與排程 ---
        for mid in ("M01", "M02", "M03"):
            m = self.drones[mid]
            m_phys = self._is_phys(m)
            if m["state"] == "PATROL":
                moved = self._move_towards(m, m["dest_x"], m["dest_y"], self.cfg.mission_speed, dt)
                if not m_phys:
                    m["ep"] = max(0.0, m["ep"] - _energy(self.cfg.alpha_m, self.cfg.beta_m, dt, moved))
                    if m["ep"] < self.cfg.safety_ep_mission:
                        m["state"] = "NEED_CHARGE"
                if _dist(m["x"], m["y"], m["dest_x"], m["dest_y"]) < 1.5:
                    m["dest_x"] = round(random.uniform(10.0, 90.0), 1)
                    m["dest_y"] = round(random.uniform(10.0, 90.0), 1)
                    if not m_phys:
                        need, _, e_end = should_request_charge(
                            (m["x"], m["y"]), (m["dest_x"], m["dest_y"]), m["ep"], self.cfg
                        )
                        if need:
                            m["state"] = "NEED_CHARGE"
                            logs.append(
                                f"{mid} 預估完賽剩 {e_end:.1f} < {self.cfg.safety_ep_mission} EP -> 請求充電"
                            )
            elif m["state"] == "NEED_CHARGE" and not m_phys:
                m["ep"] = max(0.0, m["ep"] - self.cfg.alpha_m * dt)
                res = self.assign_mission_charger(mid)
                if res.get("ok"):
                    logs.append(
                        f"{mid} 配對 {res['charger_id']} 會合 ({res['rx']}, {res['ry']})"
                    )
            elif m["state"] == "MEET UP" and m["meet_x"] is not None:
                moved = self._move_towards(m, m["meet_x"], m["meet_y"], self.cfg.mission_speed, dt)
                cid = m["paired_node"]
                c = self.drones.get(cid)
                if not m_phys:
                    m["ep"] = max(0.0, m["ep"] - _energy(self.cfg.alpha_m, self.cfg.beta_m, dt, moved))

                # 檢查雙方是否皆已抵達會合點
                arrived = c is not None and _dist(m["x"], m["y"], c["x"], c["y"]) < 2.0 and _dist(m["x"], m["y"], m["meet_x"], m["meet_y"]) < 2.0
                if arrived and not (m_phys and self._is_phys(c)):
                    # 只要非雙實體模式，皆由後台接管計時充電並寫入帳本
                    tx_id = f"tx_{uuid.uuid4().hex[:6]}"
                    m["state"] = "CHARGING"
                    c["state"] = "CHARGING"
                    m["charge_timer"] = self.cfg.charge_duration_s
                    m["active_tx"] = tx_id
                    ledger_events.append(("START", tx_id, cid, mid))
                    logs.append(f"{cid} → {mid} 抵達會合點，開始轉移 EP [{tx_id}]")
            elif m["state"] == "CHARGING":
                cid = m["paired_node"]
                c = self.drones.get(cid)
                c_phys = self._is_phys(c) if c else False
                if not (m_phys and c_phys):
                    deduct = self.cfg.transfer_rate * dt
                    gain = deduct * self.cfg.transfer_efficiency
                    loss = deduct - gain
                    tx_id = m.get("active_tx")
                    if tx_id:
                        ledger_events.append(("TICK", tx_id, deduct, gain, loss))
                    if m_phys:
                        m01_sync_gains.append((mid, gain))
                    else:
                        m["ep"] = min(m["max_ep"], m["ep"] + gain)
                    if c:
                        hover_c = self.cfg.alpha_c * dt
                        if c_phys:
                            c01_flight_ep += deduct + hover_c
                        else:
                            c["ep"] = max(0.0, c["ep"] - deduct - hover_c)
                    m["charge_timer"] = m.get("charge_timer", self.cfg.charge_duration_s) - dt
                    if m["charge_timer"] <= 0:
                        if tx_id:
                            ledger_events.append(("DONE", tx_id))
                            logs.append(f"{cid} → {mid} 充電完成 [{tx_id}]")
                        m["state"] = "PATROL"
                        m["meet_x"] = m["meet_y"] = m["paired_node"] = m["active_tx"] = None
                        if m_phys:
                            m01_charge_ends.append(mid)
                        if c:
                            c["state"] = "IDLE"
                            c["paired_node"] = None

        return logs, c01_flight_ep, c01_station_gain_ep, m01_sync_gains, m01_charge_ends, ledger_events

    def snapshot(self) -> dict[str, Any]:
        return {
            "drones": self.drones,
            "stations": STATIONS,
            "config": asdict(self.cfg),
            "map_size": MAP_SIZE,
        }


# ==============================================================================
# 4. 多參數定量對比實驗 (Benchmark Sweep)
# ==============================================================================
def run_benchmark(
    base_cfg: SimConfig,
    trials: int = 50,
    ep_min: float = 10.0,
    ep_max: float = 50.0,
    ep_step: float = 10.0,
) -> list[dict[str, Any]]:
    """掃描指定範圍與間隔的安全電量設定，計算平均任務時間延長率、單位距離耗電與最佳會合可達率。"""
    rng = random.Random(42)
    ep_step = max(1.0, float(ep_step))
    ep_min = max(0.0, float(ep_min))
    ep_max = max(ep_min, float(ep_max))

    sweep_values: list[float] = []
    val = ep_min
    while val <= ep_max + 1e-9 and len(sweep_values) < 25:
        sweep_values.append(round(val, 2))
        val += ep_step
    results = []

    # 預先產生固定一組隨機場景，確保各參數組公平比較
    scenarios = []
    for _ in range(trials):
        pm = (rng.uniform(10, 90), rng.uniform(10, 90))
        pdest = (rng.uniform(10, 90), rng.uniform(10, 90))
        pc = (rng.uniform(10, 90), rng.uniform(10, 90))
        em_now = rng.uniform(15.0, 85.0)
        ec_now = rng.uniform(220.0, 500.0)
        scenarios.append((pm, pdest, pc, em_now, ec_now))

    for sep in sweep_values:
        cfg = SimConfig(**{**asdict(base_cfg), "safety_ep_mission": sep})
        ext_rates = []
        total_dist_ep = 0.0
        total_direct_dist = 0.0
        charge_count = 0
        global_opt_hits = 0

        for pm, pdest, pc, em_now, ec_now in scenarios:
            d_direct = _dist(pm[0], pm[1], pdest[0], pdest[1])
            t_direct = d_direct / cfg.mission_speed
            e_dist_direct = cfg.beta_m * d_direct
            need, _, _ = should_request_charge(pm, pdest, em_now, cfg)

            if not need:
                ext_rates.append(0.0)
                total_dist_ep += e_dist_direct
                total_direct_dist += d_direct
            else:
                charge_count += 1
                res = solve_rendezvous(pm, pdest, pc, em_now, ec_now, cfg)
                if res["feasible"]:
                    ch = res["chosen"]
                    ext_pct = ((ch["t_total"] - t_direct) / max(t_direct, 1e-6)) * 100.0
                    ext_rates.append(ext_pct)
                    # 因距離而損失的電量：任務機繞道距離耗電 + 充電機前往會合點距離耗電
                    total_dist_ep += (cfg.beta_m * ch["dm_detour"]) + (cfg.beta_c * ch["dc"])
                    total_direct_dist += d_direct
                    if res["reached_global_opt"]:
                        global_opt_hits += 1
                else:
                    ext_rates.append(0.0)
                    total_dist_ep += e_dist_direct
                    total_direct_dist += d_direct

        avg_ext = sum(ext_rates) / len(ext_rates)
        ep_per_m = total_dist_ep / max(total_direct_dist, 1e-6)
        opt_rate = (global_opt_hits / charge_count * 100.0) if charge_count > 0 else 100.0

        results.append({
            "safety_ep": sep,
            "avg_time_ext_pct": round(avg_ext, 2),
            "ep_per_meter": round(ep_per_m, 4),
            "global_opt_reach_pct": round(opt_rate, 1),
            "charge_trigger_pct": round(charge_count / trials * 100.0, 1),
        })

    return results
