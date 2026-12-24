"""多策略對照實驗與參數敏感度分析腳本 (Quantitative Experiments Suite).

實驗項目：
  1. 多策略對照 (RTB_Station / Hover_Wait / Midpoint / Optimal)
  2. 任務機安全電量門檻敏感度 (5 ~ 50 EP)
  3. 雙機速比敏感度 (v_c / v_m = 0.30 ~ 1.00)
  4. 空中充電時長與時間效益臨界點分析 (T_charge = 5 ~ 30 s vs. RTB 20s)

輸出位置：experiments/output/ (CSV, summary.md, 可匯出高解析 PNG 的 charts.html)
"""

from dataclasses import asdict
import csv
import json
import math
import os
import random
import sys
from typing import Any

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT_DIR, "backend"))

from simulator import (
    SimConfig,
    _dist,
    _energy,
    should_request_charge,
    solve_rendezvous,
)

OUT_DIR = os.path.join(os.path.dirname(__file__), "output")
EXP_MAP_SIZE = 300.0
EXP_STATIONS = [{"id": "S1", "x": 20.0, "y": 20.0}]  # 單一角落固定基地站
RTB_STATION_TIME_S = 20.0  # 無空中充電時，返航固定站降落換電時間
RTB_FULL_EP = 100.0        # 地面換電後電量補滿至 100 EP


# ==============================================================================
# 1. 基準場景與各策略模擬評估器
# ==============================================================================
def build_scenarios(n: int = 200, seed: int = 42) -> list[tuple]:
    rng = random.Random(seed)
    scenarios = []
    for _ in range(n):
        pm = (rng.uniform(20.0, EXP_MAP_SIZE - 20.0), rng.uniform(20.0, EXP_MAP_SIZE - 20.0))
        pdest = (rng.uniform(20.0, EXP_MAP_SIZE - 20.0), rng.uniform(20.0, EXP_MAP_SIZE - 20.0))
        pc = (rng.uniform(20.0, EXP_MAP_SIZE - 20.0), rng.uniform(20.0, EXP_MAP_SIZE - 20.0))
        em_now = rng.uniform(15.0, 85.0)
        ec_now = rng.uniform(250.0, 500.0)
        scenarios.append((pm, pdest, pc, em_now, ec_now))
    return scenarios


def eval_point_metrics(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    rx: float,
    ry: float,
    em_now: float,
    cfg: SimConfig,
) -> dict[str, Any]:
    """依固定會合點 (rx, ry) 計算任務總時間、距離能耗與到達剩餘電量。"""
    dm = _dist(pm[0], pm[1], rx, ry)
    dc = _dist(pc[0], pc[1], rx, ry)
    dafter = _dist(rx, ry, pdest[0], pdest[1])

    tm = dm / cfg.mission_speed
    tc = dc / cfg.charger_speed
    t_meet = max(tm, tc)
    t_after = dafter / cfg.mission_speed
    t_total = t_meet + cfg.charge_duration_s + t_after

    # 落地等充前提：任務機抵達後不懸停，僅計自身飛行時間 tm 的時間耗損 (零等待耗損)
    em_to_meet = _energy(cfg.alpha_m, cfg.beta_m, tm, dm)
    m_arrive_ep = em_now - em_to_meet
    e_gain = cfg.transfer_rate * cfg.charge_duration_s * cfg.transfer_efficiency
    em_after = _energy(cfg.alpha_m, cfg.beta_m, t_after, dafter)
    m_end_ep = m_arrive_ep + e_gain - em_after

    return {
        "t_total": t_total,
        "dm_detour": dm + dafter,
        "dc": dc,
        "em_total": em_to_meet + em_after,
        "ec_to_meet": _energy(cfg.alpha_c, cfg.beta_c, t_meet, dc),
        "m_arrive_ep": m_arrive_ep,
        "m_end_ep": m_end_ep,
        "success": (m_arrive_ep >= 0.0 and m_end_ep >= 0.0),
    }


def eval_rtb_station(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    em_now: float,
    cfg: SimConfig,
) -> dict[str, Any]:
    """策略 1 (Baseline 使用前)：無空中充電，飛回角落基地站換滿電 (100 EP) 後再飛往目標。"""
    st = min(EXP_STATIONS, key=lambda s: _dist(pm[0], pm[1], s["x"], s["y"]))
    d_to_st = _dist(pm[0], pm[1], st["x"], st["y"])
    d_after = _dist(st["x"], st["y"], pdest[0], pdest[1])
    t_to_st = d_to_st / cfg.mission_speed
    t_after = d_after / cfg.mission_speed

    e_to_st = _energy(cfg.alpha_m, cfg.beta_m, t_to_st, d_to_st)
    e_after = _energy(cfg.alpha_m, cfg.beta_m, t_after, d_after)
    success = (em_now - e_to_st >= 0.0) and (RTB_FULL_EP - e_after >= 0.0)
    t_total = t_to_st + RTB_STATION_TIME_S + t_after
    return {
        "t_total": t_total,
        "dm_detour": d_to_st + d_after,
        "dc": 0.0,
        "em_total": e_to_st + e_after,
        "success": success,
    }


def eval_hover_wait(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    cfg: SimConfig,
) -> dict[str, Any]:
    """策略 2：任務機原地懸停等待充電機飛來。"""
    return eval_point_metrics(pm, pdest, pc, pm[0], pm[1], em_now, cfg)


def eval_midpoint(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    cfg: SimConfig,
) -> dict[str, Any]:
    """策略 3：不考慮速差，取雙機連線幾何中點；若飛不到則沿連線退回可達比例。"""
    mid_x = 0.5 * (pm[0] + pc[0])
    mid_y = 0.5 * (pm[1] + pc[1])
    res = eval_point_metrics(pm, pdest, pc, mid_x, mid_y, em_now, cfg)
    if res["m_arrive_ep"] >= 0.0:
        return res
    # 飛不到中點時，沿連線往 pm 退縮直到剛好飛得到
    for frac in (0.75, 0.5, 0.25, 0.0):
        rx = pm[0] + (mid_x - pm[0]) * frac
        ry = pm[1] + (mid_y - pm[1]) * frac
        cand = eval_point_metrics(pm, pdest, pc, rx, ry, em_now, cfg)
        if cand["m_arrive_ep"] >= 0.0 or frac == 0.0:
            return cand
    return res


def _clamp_map(x: float, y: float, map_size: float) -> tuple[float, float]:
    return max(2.0, min(map_size - 2.0, x)), max(2.0, min(map_size - 2.0, y))


def _eval_full_landing(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    rx: float,
    ry: float,
    em_now: float,
    ec_now: float,
    cfg: SimConfig,
) -> dict[str, Any]:
    t_charge = cfg.charge_duration_s
    e_transfer = cfg.transfer_rate * t_charge
    e_gain = e_transfer * cfg.transfer_efficiency

    dm = _dist(pm[0], pm[1], rx, ry)
    dc = _dist(pc[0], pc[1], rx, ry)
    dafter = _dist(rx, ry, pdest[0], pdest[1])

    tm = dm / cfg.mission_speed
    tc = dc / cfg.charger_speed
    t_meet = max(tm, tc)
    t_after = dafter / cfg.mission_speed

    em_to_meet = _energy(cfg.alpha_m, cfg.beta_m, tm, dm)  # 落地等充：零等待耗損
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
        "dm_detour": dm + dafter,
        "dc": dc,
        "em_total": em_to_meet + em_after,
        "ec_to_meet": ec_to_meet,
        "ec_hover_chg": ec_hover_chg,
        "m_arrive_ep": m_arrive_ep,
        "m_end_ep": m_end_ep,
        "c_end_ep": c_end_ep,
        "success": (m_arrive_ep >= 0.0 and m_end_ep >= 0.0),
    }


def solve_grid_landing(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    ec_now: float,
    cfg: SimConfig,
    map_size: float = EXP_MAP_SIZE,
) -> dict[str, Any]:
    """落地等充前提下的 17×17 網格求解器 (保留 global_best / miss_reason)。"""
    xs = [pm[0], pdest[0], pc[0]]
    ys = [pm[1], pdest[1], pc[1]]
    min_x, max_x = max(2.0, min(xs) - 5.0), min(map_size - 2.0, max(xs) + 5.0)
    min_y, max_y = max(2.0, min(ys) - 5.0), min(map_size - 2.0, max(ys) + 5.0)
    candidates = []
    for i in range(17):
        rx = min_x + (max_x - min_x) * i / 16.0
        for j in range(17):
            ry = min_y + (max_y - min_y) * j / 16.0
            candidates.append(_eval_full_landing(pm, pdest, pc, rx, ry, em_now, ec_now, cfg))
    candidates.append(_eval_full_landing(pm, pdest, pc, pm[0], pm[1], em_now, ec_now, cfg))

    global_best = min(candidates, key=lambda c: c["t_total"])
    ideal = [
        c for c in candidates
        if c["m_arrive_ep"] >= 0.0 and c["m_end_ep"] >= cfg.safety_ep_mission and c["c_end_ep"] >= cfg.safety_ep_charger
    ]
    fallback = [c for c in candidates if c["m_arrive_ep"] >= 0.0 and c["c_end_ep"] >= cfg.safety_ep_charger]
    charger_ok = [c for c in candidates if c["c_end_ep"] >= cfg.safety_ep_charger]
    if not charger_ok:
        return {"feasible": False, "chosen": None, "reached_global_opt": False, "miss_reason": "CHARGER_LOW"}
    if ideal:
        chosen = min(ideal, key=lambda c: c["t_total"])
    elif fallback:
        chosen = min(fallback, key=lambda c: c["t_total"])
    else:
        chosen = max(charger_ok, key=lambda c: c["m_arrive_ep"])

    tol = max(8.0, 0.08 * map_size)
    reached = _dist(chosen["rx"], chosen["ry"], global_best["rx"], global_best["ry"]) <= tol
    if reached:
        reason = "NONE"
    elif global_best["m_arrive_ep"] < 0.0:
        reason = "ARRIVE_LOW"
    elif global_best["m_end_ep"] < cfg.safety_ep_mission:
        reason = "END_SAFE_LOW"
    elif global_best["c_end_ep"] < cfg.safety_ep_charger:
        reason = "CHARGER_LOW"
    else:
        reason = "OTHER"
    return {"feasible": True, "chosen": chosen, "reached_global_opt": reached, "miss_reason": reason}


def solve_geometric_landing(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    ec_now: float,
    cfg: SimConfig,
    map_size: float = EXP_MAP_SIZE,
) -> dict[str, Any]:
    """落地等充前提下的阿波羅尼斯圓 + 橢圓切點 + 1D 邊界 (可達圓/等時圓/安全橢圓) 幾何求解器。"""
    mx, my = pm
    gx, gy = pdest
    cx, cy = pc
    dx, dy = gx - mx, gy - my
    seg_len2 = dx * dx + dy * dy
    k = cfg.charger_speed / cfg.mission_speed

    # 1) 無約束全局時間最佳點 P*
    if abs(1.0 - k) < 1e-9:
        midx, midy = 0.5 * (mx + cx), 0.5 * (my + cy)
        nx, ny = cx - mx, cy - my
        dm_side = (mx - midx) * nx + (my - midy) * ny
        dg_side = (gx - midx) * nx + (gy - midy) * ny
        if dg_side >= 0.0:
            s = max(0.0, min(1.0, (-dm_side / (dg_side - dm_side)) if abs(dg_side - dm_side) > 1e-9 else 0.0))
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
                s1 = (-b - sd) / (2.0 * seg_len2)
                s2 = (-b + sd) / (2.0 * seg_len2)
                lo, hi = max(0.0, s1), min(1.0, s2)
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
    p_opt = _eval_full_landing(pm, pdest, pc, gx_opt, gy_opt, em_now, ec_now, cfg)
    if (
        p_opt["m_arrive_ep"] >= 0.0
        and p_opt["m_end_ep"] >= cfg.safety_ep_mission
        and p_opt["c_end_ep"] >= cfg.safety_ep_charger
    ):
        return {"feasible": True, "chosen": p_opt}

    # 2) 退回可行域：提前剪枝版 1D 邊界採樣
    km = cfg.alpha_m / cfg.mission_speed + cfg.beta_m
    r_m_max = max(0.0, em_now / km)
    e_gain = cfg.transfer_rate * cfg.charge_duration_s * cfg.transfer_efficiency
    two_a = (em_now + e_gain - cfg.safety_ep_mission) / km
    d_mg = _dist(mx, my, gx, gy)
    candidates = [p_opt]

    # 若存在阿波羅尼斯圓，先檢查是否有點同時落在「安全橢圓 ∩ 可達圓」內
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
        if apo_pts:
            for ax, ay in apo_pts:
                candidates.append(_eval_full_landing(pm, pdest, pc, ax, ay, em_now, ec_now, cfg))
            ideal = [
                c for c in candidates
                if c["m_arrive_ep"] >= 0.0 and c["m_end_ep"] >= cfg.safety_ep_mission and c["c_end_ep"] >= cfg.safety_ep_charger
            ]
            if ideal:
                return {"feasible": True, "chosen": min(ideal, key=lambda c: c["t_total"])}

    # 否則僅採樣「可達圓內的綠色安全橢圓點」與「安全橢圓內的藍色可達圓點」
    if two_a >= d_mg and r_m_max > 0.5:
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
                candidates.append(_eval_full_landing(pm, pdest, pc, ex, ey, em_now, ec_now, cfg))
            rx, ry = _clamp_map(mx + r_m_max * math.cos(th), my + r_m_max * math.sin(th), map_size)
            if _dist(mx, my, rx, ry) + _dist(gx, gy, rx, ry) <= two_a + 1e-6:
                candidates.append(_eval_full_landing(pm, pdest, pc, rx, ry, em_now, ec_now, cfg))

    ideal = [
        c for c in candidates
        if c["m_arrive_ep"] >= 0.0 and c["m_end_ep"] >= cfg.safety_ep_mission and c["c_end_ep"] >= cfg.safety_ep_charger
    ]
    if ideal:
        return {"feasible": True, "chosen": min(ideal, key=lambda c: c["t_total"])}

    # 終極保底：無 ideal 可行點時，放寬安全橢圓條件，退回藍色可達圓與 pm
    candidates.append(_eval_full_landing(pm, pdest, pc, mx, my, em_now, ec_now, cfg))
    if r_m_max > 0.5:
        for i in range(72):
            th = (2.0 * math.pi * i) / 72.0
            rx, ry = _clamp_map(mx + r_m_max * math.cos(th), my + r_m_max * math.sin(th), map_size)
            candidates.append(_eval_full_landing(pm, pdest, pc, rx, ry, em_now, ec_now, cfg))
    fallback = [c for c in candidates if c["m_arrive_ep"] >= 0.0 and c["c_end_ep"] >= cfg.safety_ep_charger]
    charger_ok = [c for c in candidates if c["c_end_ep"] >= cfg.safety_ep_charger]
    if not charger_ok:
        return {"feasible": False, "chosen": None}
    if fallback:
        return {"feasible": True, "chosen": min(fallback, key=lambda c: c["t_total"])}
    return {"feasible": True, "chosen": max(charger_ok, key=lambda c: c["m_arrive_ep"])}


def eval_optimal(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    ec_now: float,
    cfg: SimConfig,
) -> dict[str, Any]:
    """策略 4 (網格法)：落地等充前提下的 17×17 網格最佳會合點。"""
    res = solve_grid_landing(pm, pdest, pc, em_now, ec_now, cfg, map_size=EXP_MAP_SIZE)
    if res["feasible"]:
        ch = res["chosen"]
        ch["reached_global_opt"] = res["reached_global_opt"]
        ch["miss_reason"] = res["miss_reason"]
        return ch
    fb = eval_hover_wait(pm, pdest, pc, em_now, cfg)
    fb["reached_global_opt"] = False
    fb["miss_reason"] = "CHARGER_LOW"
    fb["ec_hover_chg"] = cfg.alpha_c * cfg.charge_duration_s
    return fb


def eval_optimal_geometric(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    ec_now: float,
    cfg: SimConfig,
) -> dict[str, Any]:
    """策略 5 (幾何法)：阿波羅尼斯圓 + 橢圓切點 + 1D 安全邊界。"""
    res = solve_geometric_landing(pm, pdest, pc, em_now, ec_now, cfg, map_size=EXP_MAP_SIZE)
    if res["feasible"]:
        return res["chosen"]
    fb = eval_hover_wait(pm, pdest, pc, em_now, cfg)
    fb["ec_hover_chg"] = cfg.alpha_c * cfg.charge_duration_s
    return fb


# ==============================================================================
# 2. 四組實驗執行函式
# ==============================================================================
def experiment_1_strategies(scenarios: list[tuple], cfg: SimConfig) -> list[dict[str, Any]]:
    """實驗 1：在需要補能的任務子集合上比較 4 種策略。"""
    charge_cases = []
    for s in scenarios:
        pm, pdest, pc, em_now, ec_now = s
        need, _, _ = should_request_charge(pm, pdest, em_now, cfg)
        if need:
            charge_cases.append(s)

    strategies = {
        "RTB_Station (無空中充電返航)": lambda s: eval_rtb_station(s[0], s[1], s[3], cfg),
        "Hover_Wait (原地落地等充)": lambda s: eval_hover_wait(s[0], s[1], s[2], s[3], cfg),
        "Midpoint (幾何中點會合)": lambda s: eval_midpoint(s[0], s[1], s[2], s[3], cfg),
        "Optimal_Grid (17×17 網格)": lambda s: eval_optimal(s[0], s[1], s[2], s[3], s[4], cfg),
        "Optimal_Geometric (阿波羅尼斯幾何解)": lambda s: eval_optimal_geometric(s[0], s[1], s[2], s[3], s[4], cfg),
    }

    raw: dict[str, dict[str, Any]] = {}
    for name, fn in strategies.items():
        t_totals, ext_pcts, dc_list = [], [], []
        dist_ep_sum, direct_dist_sum, ok_count = 0.0, 0.0, 0
        for s in charge_cases:
            pm, pdest = s[0], s[1]
            d_direct = _dist(pm[0], pm[1], pdest[0], pdest[1])
            t_direct = d_direct / cfg.mission_speed
            out = fn(s)
            t_totals.append(out["t_total"])
            ext_pcts.append(((out["t_total"] - t_direct) / max(t_direct, 1e-6)) * 100.0)
            dist_ep_sum += cfg.beta_m * out["dm_detour"] + cfg.beta_c * out["dc"]
            direct_dist_sum += d_direct
            dc_list.append(out["dc"])
            if out["success"]:
                ok_count += 1
        raw[name] = {
            "avg_total_time_s": sum(t_totals) / len(t_totals),
            "avg_time_ext_pct": sum(ext_pcts) / len(ext_pcts),
            "dist_ep_per_direct_m": dist_ep_sum / max(direct_dist_sum, 1e-6),
            "avg_charger_dist_m": sum(dc_list) / len(dc_list),
            "success_rate_pct": ok_count / len(charge_cases) * 100.0,
        }

    rtb_time = raw["RTB_Station (無空中充電返航)"]["avg_total_time_s"]
    rows = []
    for name, m in raw.items():
        saved_pct = ((rtb_time - m["avg_total_time_s"]) / rtb_time) * 100.0
        rows.append({
            "strategy": name,
            "cases": len(charge_cases),
            "avg_total_time_s": round(m["avg_total_time_s"], 2),
            "avg_time_ext_pct": round(m["avg_time_ext_pct"], 2),
            "time_saved_vs_rtb_pct": round(saved_pct, 2),
            "dist_ep_per_direct_m": round(m["dist_ep_per_direct_m"], 4),
            "avg_charger_dist_m": round(m["avg_charger_dist_m"], 2),
            "success_rate_pct": round(m["success_rate_pct"], 1),
        })
    return rows



def experiment_2_safety_ep(
    scenarios: list[tuple],
    base_cfg: SimConfig,
    w2w_eff_by_safety: dict[int, float] | None = None,
) -> list[dict[str, Any]]:
    """實驗 2：安全電量門檻敏感度 (0 ~ 50 EP)，含全局最佳點損失來源拆解與平均任務耗能。"""
    rows = []
    for sep in range(0, 55, 5):
        cfg = SimConfig(**{**asdict(base_cfg), "safety_ep_mission": float(sep)})
        ext_rates, dc_list = [], []
        dist_ep_sum, direct_dist_sum = 0.0, 0.0
        mission_ep_sum, rtb_ep_sum = 0.0, 0.0
        charge_cnt, global_hits = 0, 0
        miss_arrive, miss_end_safe, miss_other = 0, 0, 0

        for pm, pdest, pc, em_now, ec_now in scenarios:
            d_direct = _dist(pm[0], pm[1], pdest[0], pdest[1])
            t_direct = d_direct / cfg.mission_speed
            e_direct = _energy(cfg.alpha_m, cfg.beta_m, t_direct, d_direct)
            need, _, _ = should_request_charge(pm, pdest, em_now, cfg)
            if not need:
                ext_rates.append(0.0)
                dist_ep_sum += cfg.beta_m * d_direct
                direct_dist_sum += d_direct
                mission_ep_sum += e_direct
                rtb_ep_sum += e_direct
            else:
                charge_cnt += 1
                out = eval_optimal(pm, pdest, pc, em_now, ec_now, cfg)
                rtb_out = eval_rtb_station(pm, pdest, em_now, cfg)
                ext_rates.append(((out["t_total"] - t_direct) / max(t_direct, 1e-6)) * 100.0)
                dist_ep_sum += cfg.beta_m * out["dm_detour"] + cfg.beta_c * out["dc"]
                direct_dist_sum += d_direct
                mission_ep_sum += out["em_total"]
                rtb_ep_sum += rtb_out["em_total"]
                dc_list.append(out["dc"])
                if out.get("reached_global_opt"):
                    global_hits += 1
                else:
                    reason = out.get("miss_reason", "OTHER")
                    if reason == "ARRIVE_LOW":
                        miss_arrive += 1
                    elif reason == "END_SAFE_LOW":
                        miss_end_safe += 1
                    else:
                        miss_other += 1

        avg_mission = mission_ep_sum / len(scenarios)
        eff = (w2w_eff_by_safety.get(sep, 1.0) if w2w_eff_by_safety else 1.0)
        rows.append({
            "safety_ep": sep,
            "charge_trigger_pct": round(charge_cnt / len(scenarios) * 100.0, 1),
            "avg_time_ext_pct": round(sum(ext_rates) / len(ext_rates), 2),
            "avg_mission_ep": round(avg_mission, 2),
            "w2w_eff_pct": round(eff * 100.0, 2),
            "avg_true_ep": round(avg_mission / eff, 2),
            "avg_rtb_ep": round(rtb_ep_sum / len(scenarios), 2),
            "dist_ep_per_direct_m": round(dist_ep_sum / max(direct_dist_sum, 1e-6), 4),
            "global_opt_reach_pct": round((global_hits / charge_cnt * 100.0) if charge_cnt else 100.0, 1),
            "miss_arrive_pct": round((miss_arrive / charge_cnt * 100.0) if charge_cnt else 0.0, 1),
            "miss_end_safe_pct": round((miss_end_safe / charge_cnt * 100.0) if charge_cnt else 0.0, 1),
            "miss_other_pct": round((miss_other / charge_cnt * 100.0) if charge_cnt else 0.0, 1),
            "avg_charger_dist_m": round((sum(dc_list) / len(dc_list)) if dc_list else 0.0, 2),
        })
    return rows



def experiment_3_speed_ratio(scenarios: list[tuple], base_cfg: SimConfig) -> list[dict[str, Any]]:
    """實驗 3：雙機速比敏感度 (固定 v_m = 8.0, 等距變動 v_c = 2.0 ~ 8.0)。"""
    charge_cases = [s for s in scenarios if should_request_charge(s[0], s[1], s[3], base_cfg)[0]]
    rows = []
    for vc in (2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0):
        cfg = SimConfig(**{**asdict(base_cfg), "charger_speed": vc})
        t_opt, t_mid, t_hov = [], [], []
        for pm, pdest, pc, em_now, ec_now in charge_cases:
            t_opt.append(eval_optimal(pm, pdest, pc, em_now, ec_now, cfg)["t_total"])
            t_mid.append(eval_midpoint(pm, pdest, pc, em_now, cfg)["t_total"])
            t_hov.append(eval_hover_wait(pm, pdest, pc, em_now, cfg)["t_total"])
        rows.append({
            "vc_m_per_s": vc,
            "speed_ratio_vc_vm": round(vc / cfg.mission_speed, 3),
            "optimal_avg_time_s": round(sum(t_opt) / len(t_opt), 2),
            "midpoint_avg_time_s": round(sum(t_mid) / len(t_mid), 2),
            "hover_wait_avg_time_s": round(sum(t_hov) / len(t_hov), 2),
        })
    return rows



def experiment_4_charge_time(scenarios: list[tuple], base_cfg: SimConfig) -> list[dict[str, Any]]:
    """實驗 4：固定總補能 50 EP，掃描空中充電時長 T_charge (5 ~ 50 s) 找出與地面換電之效益臨界點。"""
    charge_cases = [s for s in scenarios if should_request_charge(s[0], s[1], s[3], base_cfg)[0]]
    rtb_times = [eval_rtb_station(s[0], s[1], s[3], base_cfg)["t_total"] for s in charge_cases]
    rtb_avg = sum(rtb_times) / len(rtb_times)

    rows = []
    for t_chg in (5.0, 10.0, 20.0, 30.0, 40.0, 50.0):
        rate = 50.0 / t_chg  # 維持每次總輸出 50 EP
        cfg = SimConfig(**{**asdict(base_cfg), "charge_duration_s": t_chg, "transfer_rate": rate})
        opt_times = [eval_optimal(s[0], s[1], s[2], s[3], s[4], cfg)["t_total"] for s in charge_cases]
        opt_avg = sum(opt_times) / len(opt_times)
        rows.append({
            "charge_duration_s": t_chg,
            "transfer_rate_ep_s": round(rate, 2),
            "optimal_avg_time_s": round(opt_avg, 2),
            "rtb_avg_time_s": round(rtb_avg, 2),
            "time_advantage_s": round(rtb_avg - opt_avg, 2),
        })
    return rows


# ==============================================================================
# 2B. 實驗 5：端對端能量鏈分析 (Well-to-Wing 完整循環模擬)
# ==============================================================================
def simulate_duty_cycles(
    strategy: str,
    map_size: float,
    base_cfg: SimConfig,
    cycles: int = 100,
    seed: int = 123,
) -> dict[str, Any]:
    """模擬充電機從固定站滿電 (500 EP) 出發、連續服務並返站補滿的完整能量流向。"""
    rng = random.Random(seed)
    cfg = base_cfg
    base = (20.0, 20.0)
    e_transfer = cfg.transfer_rate * cfg.charge_duration_s
    e_delivered_per_job = e_transfer * cfg.transfer_efficiency
    e_tx_loss_per_job = e_transfer * (1.0 - cfg.transfer_efficiency)
    e_hover_per_job = cfg.alpha_c * cfg.charge_duration_s

    total_jobs = 0
    sum_station = 0.0
    sum_delivered = 0.0
    sum_fly = 0.0
    sum_wait = 0.0
    sum_hover = 0.0
    sum_tx = 0.0
    sum_rtb = 0.0

    for _ in range(cycles):
        pc = base
        ec = 500.0
        c_deliv = c_fly = c_wait = c_hover = c_tx = 0.0

        while True:
            # 抽樣一筆需要補能的任務請求
            pm = pdest = None
            em_now = 0.0
            for _ in range(80):
                cand_pm = (rng.uniform(20.0, map_size - 20.0), rng.uniform(20.0, map_size - 20.0))
                cand_pdest = (rng.uniform(20.0, map_size - 20.0), rng.uniform(20.0, map_size - 20.0))
                cand_em = rng.uniform(15.0, 85.0)
                if should_request_charge(cand_pm, cand_pdest, cand_em, cfg)[0]:
                    pm, pdest, em_now = cand_pm, cand_pdest, cand_em
                    break
            if pm is None:
                break

            if strategy == "Hover_Wait":
                rx, ry = pm
            elif strategy == "Midpoint":
                mid_x, mid_y = 0.5 * (pm[0] + pc[0]), 0.5 * (pm[1] + pc[1])
                rx, ry = pm
                for frac in (1.0, 0.75, 0.5, 0.25, 0.0):
                    tx = pm[0] + (mid_x - pm[0]) * frac
                    ty = pm[1] + (mid_y - pm[1]) * frac
                    if eval_point_metrics(pm, pdest, pc, tx, ty, em_now, cfg)["m_arrive_ep"] >= 0.0 or frac == 0.0:
                        rx, ry = tx, ty
                        break
            else:
                res = solve_grid_landing(pm, pdest, pc, em_now, ec, cfg, map_size=map_size)
                if not res["feasible"]:
                    break
                rx, ry = res["chosen"]["rx"], res["chosen"]["ry"]

            dm = _dist(pm[0], pm[1], rx, ry)
            dc = _dist(pc[0], pc[1], rx, ry)
            tm = dm / cfg.mission_speed
            tc = dc / cfg.charger_speed
            e_fly = cfg.alpha_c * tc + cfg.beta_c * dc
            e_wait = cfg.alpha_c * max(0.0, tm - tc)
            e_job = e_fly + e_wait + e_hover_per_job + e_transfer

            if ec - e_job < cfg.safety_ep_charger:
                break

            ec -= e_job
            pc = (rx, ry)
            total_jobs += 1
            c_deliv += e_delivered_per_job
            c_fly += e_fly
            c_wait += e_wait
            c_hover += e_hover_per_job
            c_tx += e_tx_loss_per_job

        # 循環結束：從最後會合點飛回固定站 S1 補滿
        d_rtb = _dist(pc[0], pc[1], base[0], base[1])
        t_rtb = d_rtb / cfg.charger_speed
        e_rtb = min(ec, cfg.alpha_c * t_rtb + cfg.beta_c * d_rtb)
        e_station = 500.0 - (ec - e_rtb)
        assert abs((c_deliv + c_fly + c_wait + c_hover + c_tx + e_rtb) - e_station) < 1e-6

        sum_station += e_station
        sum_delivered += c_deliv
        sum_fly += c_fly
        sum_wait += c_wait
        sum_hover += c_hover
        sum_tx += c_tx
        sum_rtb += e_rtb

    return {
        "avg_jobs_per_cycle": round(total_jobs / cycles, 2),
        "avg_station_ep": round(sum_station / cycles, 2),
        "delivered_pct": round(sum_delivered / sum_station * 100.0, 2),
        "fly_meet_pct": round(sum_fly / sum_station * 100.0, 2),
        "wait_pct": round(sum_wait / sum_station * 100.0, 2),
        "hover_chg_pct": round(sum_hover / sum_station * 100.0, 2),
        "tx_loss_pct": round(sum_tx / sum_station * 100.0, 2),
        "rtb_station_pct": round(sum_rtb / sum_station * 100.0, 2),
    }


def experiment_5a_energy_strategies(base_cfg: SimConfig) -> list[dict[str, Any]]:
    """實驗 5A：三種調度策略之端對端能量鏈效率比較 (300m×300m)。"""
    rows = []
    for strat, label in (
        ("Hover_Wait", "Hover_Wait (原地等充)"),
        ("Midpoint", "Midpoint (幾何中點)"),
        ("Optimal", "Optimal (本系統最佳會合)"),
    ):
        stats = simulate_duty_cycles(strat, EXP_MAP_SIZE, base_cfg, cycles=100, seed=123)
        rows.append({"strategy": label, **stats})
    return rows


def experiment_5b_energy_map_size(base_cfg: SimConfig) -> list[dict[str, Any]]:
    """實驗 5B：不同場域尺寸下，固定充電站能量端對端損耗拆解 (Optimal)。"""
    rows = []
    for msize in (100.0, 200.0, 300.0, 400.0):
        stats = simulate_duty_cycles("Optimal", msize, base_cfg, cycles=100, seed=123)
        rows.append({"map_size_m": f"{int(msize)}m×{int(msize)}m", **stats})
    return rows


def experiment_5c_energy_safety_ep(base_cfg: SimConfig) -> list[dict[str, Any]]:
    """實驗 5C：不同任務機安全電量門檻下，固定充電站能量端對端損耗拆解 (Optimal, 300m×300m)。"""
    rows = []
    for sep in range(0, 55, 5):
        cfg = SimConfig(**{**asdict(base_cfg), "safety_ep_mission": float(sep)})
        stats = simulate_duty_cycles("Optimal", EXP_MAP_SIZE, cfg, cycles=100, seed=123)
        rows.append({"safety_ep": sep, **stats})
    return rows


# ==============================================================================
# 3. 輸出 CSV、Markdown 摘要與高解析圖表網頁
# ==============================================================================
def write_csv(path: str, rows: list[dict[str, Any]]) -> None:
    if not rows:
        return
    with open(path, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def to_md_table(rows: list[dict[str, Any]]) -> str:
    if not rows:
        return ""
    headers = list(rows[0].keys())
    lines = [
        "| " + " | ".join(headers) + " |",
        "| " + " | ".join("---" for _ in headers) + " |",
    ]
    for r in rows:
        lines.append("| " + " | ".join(str(r[h]) for h in headers) + " |")
    return "\n".join(lines)


def write_charts_html(path: str, exp1: list, exp2: list, exp3: list, exp4: list, exp5a: list, exp5b: list) -> None:
    html = f"""<!DOCTYPE html>
<html lang="zh-Hant">
<head>
  <meta charset="UTF-8" />
  <title>UAV Mid-Air Charging — 定量實驗圖表 (簡報/論文匯出用)</title>
  <script src="https://cdn.jsdelivr.net/npm/chart.js@4.4.7/dist/chart.umd.min.js"></script>
  <style>
    body {{ font-family: "Segoe UI", system-ui, sans-serif; background: #f1f5f9; color: #0f172a; margin: 0; padding: 24px; }}
    h1 {{ margin: 0 0 8px 0; font-size: 1.5rem; }}
    p.sub {{ margin: 0 0 20px 0; color: #475569; }}
    .grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(520px, 1fr)); gap: 20px; }}
    .card {{ background: #ffffff; border: 1px solid #cbd5e1; border-radius: 10px; padding: 18px; box-shadow: 0 1px 3px rgba(0,0,0,0.06); }}
    .card h3 {{ margin: 0 0 10px 0; font-size: 1.05rem; }}
    button {{ margin-top: 10px; background: #2563eb; color: #fff; border: none; padding: 7px 14px; border-radius: 6px; cursor: pointer; font-size: 0.85rem; }}
    button:hover {{ background: #1d4ed8; }}
  </style>
</head>
<body>
  <h1>無人機空中充電系統 — 多策略對照與參數敏感度定量實驗 (300m×300m, 單一基地, N=200)</h1>
  <p class="sub">場域：300m × 300m ｜ 固定基地：S1(20, 20) ｜ 地面換電：{RTB_STATION_TIME_S}s (換滿 {RTB_FULL_EP} EP) ｜ 前提：任務機抵達會合點後可落地等充（零等待耗損）</p>
  <div class="grid">
    <div class="card">
      <h3>實驗 1：五種補能策略平均任務總時間 (s) 與成功率 (%)</h3>
      <canvas id="c1" height="190"></canvas>
      <button onclick="saveChart(ch1, 'exp1_strategy_comparison.png')">下載高解析 PNG</button>
    </div>
    <div class="card">
      <h3>實驗 2：安全電量門檻敏感度 (時間延長率 vs. 全局最佳點可達率)</h3>
      <canvas id="c2" height="190"></canvas>
      <button onclick="saveChart(ch2, 'exp2_safety_ep_sensitivity.png')">下載高解析 PNG</button>
    </div>
    <div class="card">
      <h3>實驗 2B：全局最佳會合點可達率與損失來源拆解 (%)</h3>
      <canvas id="c2b" height="190"></canvas>
      <button onclick="saveChart(ch2b, 'exp2b_global_opt_loss_breakdown.png')">下載高解析 PNG</button>
    </div>
    <div class="card">
      <h3>實驗 2C：安全電量門檻對平均任務耗能之影響 (EP)</h3>
      <canvas id="c2c" height="190"></canvas>
      <button onclick="saveChart(ch2c, 'exp2c_avg_mission_energy.png')">下載高解析 PNG</button>
    </div>
    <div class="card">
      <h3>實驗 3：速度比敏感度 (固定任務機 <i>v</i><sub>m</sub> = 8.0 m/s，變動充電機 <i>v</i><sub>c</sub>)</h3>
      <canvas id="c3" height="190"></canvas>
      <button onclick="saveChart(ch3, 'exp3_speed_ratio_sensitivity.png')">下載高解析 PNG</button>
    </div>
    <div class="card">
      <h3>實驗 4：平均任務總時間對比</h3>
      <canvas id="c4" height="190"></canvas>
      <button onclick="saveChart(ch4, 'exp4_charge_duration_crossover.png')">下載高解析 PNG</button>
    </div>
    <div class="card">
      <h3>實驗 5A：充電站能量端對端流向拆解 — 三策略對比 (300m×300m)</h3>
      <canvas id="c5a" height="190"></canvas>
      <button onclick="saveChart(ch5a, 'exp5a_energy_chain_strategies.png')">下載高解析 PNG</button>
    </div>
    <div class="card">
      <h3>實驗 5B：充電站能量端對端流向拆解 — 場域尺寸變化 (Optimal)</h3>
      <canvas id="c5b" height="190"></canvas>
      <button onclick="saveChart(ch5b, 'exp5b_energy_chain_map_size.png')">下載高解析 PNG</button>
    </div>
  </div>

  <script>
    const exp1 = {json.dumps(exp1, ensure_ascii=False)};
    const exp2 = {json.dumps(exp2, ensure_ascii=False)};
    const exp3 = {json.dumps(exp3, ensure_ascii=False)};
    const exp4 = {json.dumps(exp4, ensure_ascii=False)};
    const exp5a = {json.dumps(exp5a, ensure_ascii=False)};
    const exp5b = {json.dumps(exp5b, ensure_ascii=False)};

    const whiteBgPlugin = {{
      id: 'whiteBg',
      beforeDraw: (chart) => {{
        const ctx = chart.ctx;
        ctx.save();
        ctx.fillStyle = '#ffffff';
        ctx.fillRect(0, 0, chart.width, chart.height);
        ctx.restore();
      }}
    }};

    // 將軸標題中的 {{sub}} 繪製成真正的 Canvas 下標，確保匯出 PNG 同樣清晰
    const subAxisTitlePlugin = {{
      id: 'subAxisTitle',
      afterDraw: (chart) => {{
        const text = chart.options.plugins?.subAxisTitle?.text;
        if (!text) return;
        const {{ ctx, chartArea }} = chart;
        const tokens = [];
        const re = /\\{{([^}}]+)\\}}|([^{{}}]+)/g;
        let m;
        while ((m = re.exec(text)) !== null) {{
          if (m[1]) tokens.push({{ text: m[1], sub: true }});
          else if (m[2]) tokens.push({{ text: m[2], sub: false }});
        }}
        const baseFont = '600 12px "Segoe UI", system-ui, sans-serif';
        const subFont = '600 9px "Segoe UI", system-ui, sans-serif';
        ctx.save();
        let totalW = 0;
        for (const t of tokens) {{
          ctx.font = t.sub ? subFont : baseFont;
          totalW += ctx.measureText(t.text).width;
        }}
        let x = (chartArea.left + chartArea.right) / 2 - totalW / 2;
        const y = chart.height - 8;
        ctx.fillStyle = '#475569';
        ctx.textBaseline = 'alphabetic';
        for (const t of tokens) {{
          ctx.font = t.sub ? subFont : baseFont;
          ctx.fillText(t.text, x, t.sub ? y + 3 : y);
          x += ctx.measureText(t.text).width;
        }}
        ctx.restore();
      }}
    }};

    Chart.register(whiteBgPlugin, subAxisTitlePlugin);
    Chart.defaults.devicePixelRatio = 2;

    const ch1 = new Chart(document.getElementById('c1'), {{
      type: 'bar',
      data: {{
        labels: exp1.map(r => r.strategy),
        datasets: [
          {{ label: '平均任務總時間 (s)', data: exp1.map(r => r.avg_total_time_s), backgroundColor: '#2563eb', yAxisID: 'y' }},
          {{ label: '任務成功率 (%)', data: exp1.map(r => r.success_rate_pct), backgroundColor: '#16a34a', yAxisID: 'y1' }}
        ]
      }},
      options: {{
        scales: {{
          y: {{ position: 'left', beginAtZero: true, title: {{ display: true, text: '秒 (s)' }} }},
          y1: {{ position: 'right', min: 0, max: 110, grid: {{ drawOnChartArea: false }}, title: {{ display: true, text: '成功率 (%)' }} }}
        }}
      }}
    }});

    const ch2 = new Chart(document.getElementById('c2'), {{
      type: 'line',
      data: {{
        labels: exp2.map(r => `${{r.safety_ep}} EP`),
        datasets: [
          {{ label: '平均任務時間延長率 (%)', data: exp2.map(r => r.avg_time_ext_pct), borderColor: '#2563eb', backgroundColor: '#2563eb', yAxisID: 'y', tension: 0.2 }},
          {{ label: '全局最佳會合點可達率 (%)', data: exp2.map(r => r.global_opt_reach_pct), borderColor: '#16a34a', backgroundColor: '#16a34a', yAxisID: 'y1', tension: 0.2 }}
        ]
      }},
      options: {{
        scales: {{
          y: {{ position: 'left', beginAtZero: true, title: {{ display: true, text: '時間延長率 (%)' }} }},
          y1: {{ position: 'right', min: 0, max: 105, grid: {{ drawOnChartArea: false }}, title: {{ display: true, text: '可達率 (%)' }} }}
        }}
      }}
    }});

    const ch2bDatasets = [
      {{ label: '達全局最佳點 (%)', data: exp2.map(r => r.global_opt_reach_pct), backgroundColor: '#16a34a' }},
      {{ label: '損失：飛不到最佳點 (%)', data: exp2.map(r => r.miss_arrive_pct), backgroundColor: '#dc2626' }},
      {{ label: '損失：終點餘電低於安全門檻 (%)', data: exp2.map(r => r.miss_end_safe_pct), backgroundColor: '#f59e0b' }}
    ];
    if (exp2.some(r => r.miss_other_pct > 0)) {{
      ch2bDatasets.push({{ label: '損失：充電機餘電不足/其他 (%)', data: exp2.map(r => r.miss_other_pct), backgroundColor: '#64748b' }});
    }}
    const ch2b = new Chart(document.getElementById('c2b'), {{
      type: 'bar',
      data: {{
        labels: exp2.map(r => `${{r.safety_ep}} EP`),
        datasets: ch2bDatasets
      }},
      options: {{
        scales: {{
          x: {{ stacked: true }},
          y: {{ stacked: true, min: 0, max: 100, title: {{ display: true, text: '比例 (%)' }} }}
        }}
      }}
    }});

    const ch2c = new Chart(document.getElementById('c2c'), {{
      type: 'line',
      data: {{
        labels: exp2.map(r => `${{r.safety_ep}} EP`),
        datasets: [
          {{ label: '平均任務機耗能 (EP)', data: exp2.map(r => r.avg_mission_ep), borderColor: '#2563eb', backgroundColor: '#2563eb', tension: 0.2 }},
          {{ label: '真實端對端耗能 (任務機 ÷ 穩態轉換率, EP)', data: exp2.map(r => r.avg_true_ep), borderColor: '#7c3aed', backgroundColor: '#7c3aed', borderWidth: 2.5, tension: 0.2 }},
          {{ label: 'RTB 無空中充電返航基準 (EP)', data: exp2.map(r => r.avg_rtb_ep), borderColor: '#dc2626', borderDash: [6, 4], tension: 0.2 }}
        ]
      }},
      options: {{
        scales: {{
          y: {{ beginAtZero: true, title: {{ display: true, text: '平均耗能 (EP)' }} }}
        }}
      }}
    }});

    const ch3 = new Chart(document.getElementById('c3'), {{
      type: 'line',
      data: {{
        datasets: [
          {{ label: 'Optimal (本系統)', data: exp3.map(r => ({{ x: r.vc_m_per_s, y: r.optimal_avg_time_s }})), borderColor: '#2563eb', tension: 0.2 }},
          {{ label: 'Midpoint (幾何中點)', data: exp3.map(r => ({{ x: r.vc_m_per_s, y: r.midpoint_avg_time_s }})), borderColor: '#d97706', tension: 0.2 }},
          {{ label: 'Hover_Wait (原地等充)', data: exp3.map(r => ({{ x: r.vc_m_per_s, y: r.hover_wait_avg_time_s }})), borderColor: '#dc2626', tension: 0.2 }}
        ]
      }},
      options: {{
        layout: {{ padding: {{ bottom: 26 }} }},
        plugins: {{
          subAxisTitle: {{ text: '充電機速度 v{{c}} (m/s) ｜ 固定 v{{m}} = 8.0 m/s' }}
        }},
        scales: {{
          x: {{ type: 'linear', min: 2, max: 8, ticks: {{ stepSize: 1 }} }},
          y: {{ title: {{ display: true, text: '平均任務總時間 (s)' }} }}
        }}
      }}
    }});

    const ch4 = new Chart(document.getElementById('c4'), {{
      type: 'line',
      data: {{
        labels: exp4.map(r => `空中 ${{r.charge_duration_s}}s (${{r.transfer_rate_ep_s}} EP/s)`),
        datasets: [
          {{ label: 'Optimal 空中充電總時間 (固定補 50 EP)', data: exp4.map(r => r.optimal_avg_time_s), borderColor: '#2563eb', tension: 0.2 }},
          {{ label: 'RTB 地面換電總時間 (換電 {RTB_STATION_TIME_S}s 滿 100 EP)', data: exp4.map(r => r.rtb_avg_time_s), borderColor: '#dc2626', borderDash: [6, 4], tension: 0 }}
        ]
      }},
      options: {{
        layout: {{ padding: {{ bottom: 26 }} }},
        plugins: {{
          subAxisTitle: {{ text: '空中充電時間 T{{charge}} (s) ｜ 地面換電 T{{station}} = {RTB_STATION_TIME_S}s' }}
        }},
        scales: {{
          y: {{ title: {{ display: true, text: '平均任務總時間 (s)' }} }}
        }}
      }}
    }});

    function makeEnergyDatasets(rows) {{
      return [
        {{ label: '真正轉移至任務機 (%)', data: rows.map(r => r.delivered_pct), backgroundColor: '#16a34a' }},
        {{ label: '有線轉移損耗 10% (%)', data: rows.map(r => r.tx_loss_pct), backgroundColor: '#eab308' }},
        {{ label: '充電期間懸停耗損 (%)', data: rows.map(r => r.hover_chg_pct), backgroundColor: '#a855f7' }},
        {{ label: '充電機等待懸停耗損 (%)', data: rows.map(r => r.wait_pct), backgroundColor: '#06b6d4' }},
        {{ label: '充電機赴會移動耗損 (%)', data: rows.map(r => r.fly_meet_pct), backgroundColor: '#2563eb' }},
        {{ label: '充電機返站補電耗損 (%)', data: rows.map(r => r.rtb_station_pct), backgroundColor: '#dc2626' }}
      ];
    }}

    const ch5a = new Chart(document.getElementById('c5a'), {{
      type: 'bar',
      data: {{ labels: exp5a.map(r => r.strategy), datasets: makeEnergyDatasets(exp5a) }},
      options: {{
        scales: {{
          x: {{ stacked: true }},
          y: {{ stacked: true, min: 0, max: 100, title: {{ display: true, text: '佔充電站輸出總能量比例 (%)' }} }}
        }}
      }}
    }});

    const ch5b = new Chart(document.getElementById('c5b'), {{
      type: 'bar',
      data: {{ labels: exp5b.map(r => r.map_size_m), datasets: makeEnergyDatasets(exp5b) }},
      options: {{
        scales: {{
          x: {{ stacked: true }},
          y: {{ stacked: true, min: 0, max: 100, title: {{ display: true, text: '佔充電站輸出總能量比例 (%)' }} }}
        }}
      }}
    }});

    function saveChart(chart, filename) {{
      const a = document.createElement('a');
      a.href = chart.toBase64Image('image/png', 1.0);
      a.download = filename;
      a.click();
    }}
  </script>
</body>
</html>
"""
    with open(path, "w", encoding="utf-8") as f:
        f.write(html)


def main() -> None:
    os.makedirs(OUT_DIR, exist_ok=True)
    cfg = SimConfig()
    scenarios = build_scenarios(n=200, seed=42)

    exp5a = experiment_5a_energy_strategies(cfg)
    exp5b = experiment_5b_energy_map_size(cfg)
    exp5c = experiment_5c_energy_safety_ep(cfg)
    eff_map = {int(r["safety_ep"]): r["delivered_pct"] / 100.0 for r in exp5c}

    exp1 = experiment_1_strategies(scenarios, cfg)
    exp2 = experiment_2_safety_ep(scenarios, cfg, w2w_eff_by_safety=eff_map)
    exp3 = experiment_3_speed_ratio(scenarios, cfg)
    exp4 = experiment_4_charge_time(scenarios, cfg)

    write_csv(os.path.join(OUT_DIR, "strategy_comparison.csv"), exp1)
    write_csv(os.path.join(OUT_DIR, "sensitivity_safety_ep.csv"), exp2)
    write_csv(os.path.join(OUT_DIR, "sensitivity_speed_ratio.csv"), exp3)
    write_csv(os.path.join(OUT_DIR, "sensitivity_charge_time.csv"), exp4)
    write_csv(os.path.join(OUT_DIR, "energy_chain_strategies.csv"), exp5a)
    write_csv(os.path.join(OUT_DIR, "energy_chain_map_size.csv"), exp5b)
    write_csv(os.path.join(OUT_DIR, "energy_chain_safety_ep.csv"), exp5c)

    summary = "\n".join([
        "# 無人機空中充電系統 — 定量實驗結果摘要 (300m×300m, 單一基地, N=200)",
        "",
        f"預設參數：場域 `{EXP_MAP_SIZE}m×{EXP_MAP_SIZE}m`, 單一基地 `S1(20, 20)`, `v_m={cfg.mission_speed} m/s`, `v_c={cfg.charger_speed} m/s`, "
        f"`α_m={cfg.alpha_m}`, `β_m={cfg.beta_m}`, `α_c={cfg.alpha_c}`, `β_c={cfg.beta_c}`, "
        f"`T_charge={cfg.charge_duration_s}s`, `η={cfg.transfer_efficiency}`, `safety_ep={cfg.safety_ep_mission} EP`, `RTB換電={RTB_STATION_TIME_S}s (滿 {RTB_FULL_EP} EP)`",
        "",
        "## 實驗 1：多策略對照（需補能任務子集合）",
        to_md_table(exp1),
        "",
        "## 實驗 2：任務機安全電量門檻敏感度 (0 ~ 50 EP)",
        to_md_table(exp2),
        "",
        "## 實驗 3：速度比敏感度 (固定任務機 v<sub>m</sub> = 8.0 m/s，變動充電機 v<sub>c</sub> = 2.0 ~ 8.0 m/s)",
        to_md_table(exp3),
        "",
        f"## 實驗 4：平均任務總時間對比 (空中充電 T<sub>charge</sub> 固定補 50 EP vs. 地面換電 T<sub>station</sub> = {RTB_STATION_TIME_S}s 滿 {RTB_FULL_EP} EP)",
        to_md_table(exp4),
        "",
        "## 實驗 5A：端對端能量鏈拆解 — 三策略對比 (300m×300m, 100 完整循環)",
        to_md_table(exp5a),
        "",
        "## 實驗 5B：端對端能量鏈拆解 — 場域尺寸變化 (Optimal, 100 完整循環)",
        to_md_table(exp5b),
        "",
        "## 實驗 5C：端對端能量鏈拆解 — 任務機安全電量門檻變化 (Optimal, 300m×300m, 100 完整循環)",
        to_md_table(exp5c),
        "",
    ])
    with open(os.path.join(OUT_DIR, "summary.md"), "w", encoding="utf-8") as f:
        f.write(summary)

    write_charts_html(os.path.join(OUT_DIR, "charts.html"), exp1, exp2, exp3, exp4, exp5a, exp5b)
    print(f"All 5 experiments completed. Outputs saved to: {OUT_DIR}")


if __name__ == "__main__":
    main()
