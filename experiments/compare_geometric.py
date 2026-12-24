"""阿波羅尼斯圓 + 橢圓切點 幾何求解器 vs. 現有 17×17 網格求解器 對比實驗。

目的：獨立於即時模擬器 (backend/simulator.py 保持不動)，
在相同的 300m×300m 單一基地基準場景 (N=200, seed=42) 上定量比較：
  1. 計算速度 (µs / 次)
  2. 無電量限制全局最小 t_total 之精度差異 (網格離散誤差)
  3. 含電量限制後之成功率、平均總時間、單位距離耗能
  4. 情況一 (MG 交阿波羅尼斯圓) 與 情況二 (橢圓切點) 分布與充電機距離節省
"""

import math
import os
import sys
import time
from typing import Any

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT_DIR, "backend"))
sys.path.insert(0, os.path.join(ROOT_DIR, "experiments"))

from simulator import SimConfig, _dist, _energy, should_request_charge, solve_rendezvous
from run_experiments import EXP_MAP_SIZE, build_scenarios


def _eval_point(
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
    t_total = t_meet + t_charge + t_after

    # 落地等充前提：任務機抵達後不懸停，僅計自身飛行時間 tm 的時間耗損 (零等待耗損)
    em_to_meet = _energy(cfg.alpha_m, cfg.beta_m, tm, dm)
    ec_to_meet = _energy(cfg.alpha_c, cfg.beta_c, t_meet, dc)
    ec_hover_chg = cfg.alpha_c * t_charge
    em_after = _energy(cfg.alpha_m, cfg.beta_m, t_after, dafter)

    m_arrive_ep = em_now - em_to_meet
    m_end_ep = m_arrive_ep + e_gain - em_after
    c_end_ep = ec_now - ec_to_meet - ec_hover_chg - e_transfer

    return {
        "rx": rx,
        "ry": ry,
        "t_total": t_total,
        "t_meet": t_meet,
        "m_arrive_ep": m_arrive_ep,
        "m_end_ep": m_end_ep,
        "c_end_ep": c_end_ep,
        "em_total": em_to_meet + em_after,
        "dc": dc,
        "dm_detour": dm + dafter,
    }


def _clamp_map(x: float, y: float, map_size: float) -> tuple[float, float]:
    return (
        max(2.0, min(map_size - 2.0, x)),
        max(2.0, min(map_size - 2.0, y)),
    )


def _solve_unconstrained_geometric(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    vm: float,
    vc: float,
) -> tuple[float, float, str]:
    """回傳 (rx, ry, case_tag)；支援 v_c < v_m 阿波羅尼斯圓與 v_c == v_m 中垂線。"""
    mx, my = pm
    gx, gy = pdest
    cx, cy = pc
    dx, dy = gx - mx, gy - my
    seg_len2 = dx * dx + dy * dy

    k = vc / vm
    if abs(1.0 - k) < 1e-9:
        # v_c == v_m：等時軌跡退化為 MC 中垂線，t_c <= t_m 為靠近 C 的半平面
        midx, midy = 0.5 * (mx + cx), 0.5 * (my + cy)
        nx, ny = cx - mx, cy - my
        dm_side = (mx - midx) * nx + (my - midy) * ny
        dg_side = (gx - midx) * nx + (gy - midy) * ny
        if dg_side >= 0.0:
            denom = dg_side - dm_side
            s = (-dm_side / denom) if abs(denom) > 1e-9 else 0.0
            s = max(0.0, min(1.0, s))
            return mx + s * dx, my + s * dy, "CASE1"
        # 鏡射 G 到中垂線另一側求最小 |MP|+|PG|
        n2 = nx * nx + ny * ny
        if n2 < 1e-9:
            return mx, my, "CASE1"
        dist_g = dg_side / n2
        gx_ref, gy_ref = gx - 2.0 * dist_g * nx, gy - 2.0 * dist_g * ny
        denom = (gx_ref - mx) * nx + (gy_ref - my) * ny
        s = (-dm_side / denom) if abs(denom) > 1e-9 else 0.5
        s = max(0.0, min(1.0, s))
        return mx + s * (gx_ref - mx), my + s * (gy_ref - my), "CASE2"

    # 一般情況 (v_c < v_m)：阿波羅尼斯圓 |PC| / |PM| = k
    denom = 1.0 - k * k
    ox = (cx - k * k * mx) / denom
    oy = (cy - k * k * my) / denom
    r = k * _dist(mx, my, cx, cy) / abs(denom)

    if r < 1e-9:
        return ox, oy, "CASE1"

    # --- 情況一：檢查線段 MG 是否與閉圓盤 (O, R) 相交 ---
    if seg_len2 > 1e-12:
        fx, fy = mx - ox, my - oy
        a = seg_len2
        b = 2.0 * (fx * dx + fy * dy)
        c = fx * fx + fy * fy - r * r
        disc = b * b - 4.0 * a * c
        if disc >= 0.0:
            sqrt_d = math.sqrt(disc)
            s1 = (-b - sqrt_d) / (2.0 * a)
            s2 = (-b + sqrt_d) / (2.0 * a)
            lo, hi = max(0.0, s1), min(1.0, s2)
            if lo <= hi:
                # 選取最靠近 M 的交點 lo，讓充電機最早完成並飛最少距離
                return mx + lo * dx, my + lo * dy, "CASE1"

    # --- 情況二：MG 不相交 -> 在圓周 P(θ) 上最小化 |MP| + |GP| (橢圓切點) ---
    def obj(theta: float) -> float:
        px = ox + r * math.cos(theta)
        py = oy + r * math.sin(theta)
        return _dist(mx, my, px, py) + _dist(gx, gy, px, py)

    # 粗掃 72 個角度 (5° 間隔) 避免局部極值
    best_th = 0.0
    best_val = float("inf")
    step = (2.0 * math.pi) / 72.0
    for i in range(72):
        th = i * step
        val = obj(th)
        if val < best_val:
            best_val = val
            best_th = th

    # 黃金分割搜尋精修至誤差 < 1e-7 m
    phi = (math.sqrt(5.0) - 1.0) / 2.0
    left = best_th - step
    right = best_th + step
    c_th = right - phi * (right - left)
    d_th = left + phi * (right - left)
    fc, fd = obj(c_th), obj(d_th)
    for _ in range(40):
        if fc < fd:
            right = d_th
            d_th, fd = c_th, fc
            c_th = right - phi * (right - left)
            fc = obj(c_th)
        else:
            left = c_th
            c_th, fc = d_th, fd
            d_th = left + phi * (right - left)
            fd = obj(d_th)

    th_star = 0.5 * (left + right)
    return ox + r * math.cos(th_star), oy + r * math.sin(th_star), "CASE2"


def solve_geometric(
    pm: tuple[float, float],
    pdest: tuple[float, float],
    pc: tuple[float, float],
    em_now: float,
    ec_now: float,
    cfg: SimConfig,
    map_size: float = EXP_MAP_SIZE,
) -> dict[str, Any]:
    gx_opt, gy_opt, case_tag = _solve_unconstrained_geometric(
        pm, pdest, pc, cfg.mission_speed, cfg.charger_speed
    )
    gx_opt, gy_opt = _clamp_map(gx_opt, gy_opt, map_size)
    p_opt = _eval_point(pm, pdest, pc, gx_opt, gy_opt, em_now, ec_now, cfg)

    def is_ideal(p: dict[str, Any]) -> bool:
        return (
            p["m_arrive_ep"] >= 0.0
            and p["m_end_ep"] >= cfg.safety_ep_mission
            and p["c_end_ep"] >= cfg.safety_ep_charger
        )

    def is_fallback(p: dict[str, Any]) -> bool:
        return p["m_arrive_ep"] >= 0.0 and p["c_end_ep"] >= cfg.safety_ep_charger

    # 最佳幾何點直接滿足所有電量限制 -> O(1) 立即回傳！
    if is_ideal(p_opt):
        return {
            "feasible": True,
            "chosen": p_opt,
            "case": case_tag,
            "used_fallback": False,
        }

    # --- 需退回可行域：建構輕量 1D 邊界候選點 ---
    # 1) M -> P* 連線採樣 (涵蓋可達邊界)
    # 2) M -> G 連線採樣 (使用者步驟 6)
    # 3) 以 M 為圓心、可達半徑 R_m 上的圓弧採樣 (朝 C / G 兩側)
    # 4) 原地等充 pm 與充電機位置 pc
    # 落地等充前提下，M 可達範圍是精確圓盤 (O=M, R=r_m_max)，與 C 位置完全無關！
    r_m_max = max(0.0, em_now / (cfg.alpha_m / cfg.mission_speed + cfg.beta_m))
    candidates = [p_opt, _eval_point(pm, pdest, pc, pm[0], pm[1], em_now, ec_now, cfg)]
    for t in (0.15, 0.3, 0.45, 0.6, 0.75, 0.9):
        rx, ry = _clamp_map(pm[0] + t * (gx_opt - pm[0]), pm[1] + t * (gy_opt - pm[1]), map_size)
        candidates.append(_eval_point(pm, pdest, pc, rx, ry, em_now, ec_now, cfg))
        rx2, ry2 = _clamp_map(pm[0] + t * (pdest[0] - pm[0]), pm[1] + t * (pdest[1] - pm[1]), map_size)
        candidates.append(_eval_point(pm, pdest, pc, rx2, ry2, em_now, ec_now, cfg))

    if r_m_max > 0.5:
        for i in range(72):
            th = (2.0 * math.pi * i) / 72.0
            rx, ry = _clamp_map(pm[0] + r_m_max * math.cos(th), pm[1] + r_m_max * math.sin(th), map_size)
            candidates.append(_eval_point(pm, pdest, pc, rx, ry, em_now, ec_now, cfg))

    # 若存在阿波羅尼斯圓且部分落在 M 可達圓內，採樣圓周上的點
    k = cfg.charger_speed / cfg.mission_speed
    if abs(1.0 - k) >= 1e-9:
        denom = 1.0 - k * k
        ox = (pc[0] - k * k * pm[0]) / denom
        oy = (pc[1] - k * k * pm[1]) / denom
        r_apo = k * _dist(pm[0], pm[1], pc[0], pc[1]) / abs(denom)
        for i in range(72):
            th = (2.0 * math.pi * i) / 72.0
            ax, ay = _clamp_map(ox + r_apo * math.cos(th), oy + r_apo * math.sin(th), map_size)
            if _dist(pm[0], pm[1], ax, ay) <= r_m_max + 1e-6:
                candidates.append(_eval_point(pm, pdest, pc, ax, ay, em_now, ec_now, cfg))

    # --- 終點安全電量橢圓：|MP| + |PG| <= 2a (m_end_ep == safety_ep_mission) ---
    km = cfg.alpha_m / cfg.mission_speed + cfg.beta_m
    e_gain = cfg.transfer_rate * cfg.charge_duration_s * cfg.transfer_efficiency
    budget = em_now + e_gain - cfg.safety_ep_mission
    d_mg = _dist(pm[0], pm[1], pdest[0], pdest[1])
    if budget > 0.0 and km > 0.0:
        a_axis = (budget / km) * 0.5
        c_focus = d_mg * 0.5
        if a_axis >= c_focus:
            b_axis = math.sqrt(max(0.0, a_axis * a_axis - c_focus * c_focus))
            mid_x = 0.5 * (pm[0] + pdest[0])
            mid_y = 0.5 * (pm[1] + pdest[1])
            phi = math.atan2(pdest[1] - pm[1], pdest[0] - pm[0])
            cos_p, sin_p = math.cos(phi), math.sin(phi)
            for i in range(72):
                th = (2.0 * math.pi * i) / 72.0
                lx = a_axis * math.cos(th)
                ly = b_axis * math.sin(th)
                ex = mid_x + lx * cos_p - ly * sin_p
                ey = mid_y + lx * sin_p + ly * cos_p
                ex, ey = _clamp_map(ex, ey, map_size)
                candidates.append(_eval_point(pm, pdest, pc, ex, ey, em_now, ec_now, cfg))

    ideal = [c for c in candidates if is_ideal(c)]
    fallback = [c for c in candidates if is_fallback(c)]
    charger_ok = [c for c in candidates if c["c_end_ep"] >= cfg.safety_ep_charger]

    if not charger_ok:
        return {"feasible": False, "case": case_tag, "used_fallback": True}

    if ideal:
        chosen = min(ideal, key=lambda c: c["t_total"])
    elif fallback:
        chosen = min(fallback, key=lambda c: c["t_total"])
    else:
        chosen = max(charger_ok, key=lambda c: c["m_arrive_ep"])

    return {
        "feasible": True,
        "chosen": chosen,
        "case": case_tag,
        "used_fallback": True,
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
    """相同落地等充前提下的 17×17 網格求解器 (公平對比)。"""
    xs = [pm[0], pdest[0], pc[0]]
    ys = [pm[1], pdest[1], pc[1]]
    min_x, max_x = max(2.0, min(xs) - 5.0), min(map_size - 2.0, max(xs) + 5.0)
    min_y, max_y = max(2.0, min(ys) - 5.0), min(map_size - 2.0, max(ys) + 5.0)
    candidates = []
    for i in range(17):
        rx = min_x + (max_x - min_x) * i / 16.0
        for j in range(17):
            ry = min_y + (max_y - min_y) * j / 16.0
            candidates.append(_eval_point(pm, pdest, pc, rx, ry, em_now, ec_now, cfg))
    candidates.append(_eval_point(pm, pdest, pc, pm[0], pm[1], em_now, ec_now, cfg))

    ideal = [
        c for c in candidates
        if c["m_arrive_ep"] >= 0.0
        and c["m_end_ep"] >= cfg.safety_ep_mission
        and c["c_end_ep"] >= cfg.safety_ep_charger
    ]
    fallback = [
        c for c in candidates
        if c["m_arrive_ep"] >= 0.0 and c["c_end_ep"] >= cfg.safety_ep_charger
    ]
    charger_ok = [c for c in candidates if c["c_end_ep"] >= cfg.safety_ep_charger]
    if not charger_ok:
        return {"feasible": False}
    if ideal:
        chosen = min(ideal, key=lambda c: c["t_total"])
    elif fallback:
        chosen = min(fallback, key=lambda c: c["t_total"])
    else:
        chosen = max(charger_ok, key=lambda c: c["m_arrive_ep"])
    return {"feasible": True, "chosen": chosen}


def main() -> None:
    cfg = SimConfig(safety_ep_mission=25.0)
    scenarios = build_scenarios(n=200, seed=42)
    need_cases = [s for s in scenarios if should_request_charge(s[0], s[1], s[3], cfg)]

    print(f"前提假設：任務機到達會合點後可落地等充 (零等待耗損)")
    print(f"場景總數: {len(scenarios)} | 需補能場景: {len(need_cases)} (300m×300m, seed=42)")
    print("-" * 72)

    # 計時比較
    t0 = time.perf_counter()
    grid_res = [
        solve_grid_landing(pm, pdest, pc, em, ec, cfg, map_size=EXP_MAP_SIZE)
        for pm, pdest, pc, em, ec in need_cases
    ]
    t_grid_ms = (time.perf_counter() - t0) * 1000.0 / len(need_cases)

    t0 = time.perf_counter()
    geo_res = [
        solve_geometric(pm, pdest, pc, em, ec, cfg, map_size=EXP_MAP_SIZE)
        for pm, pdest, pc, em, ec in need_cases
    ]
    t_geo_ms = (time.perf_counter() - t0) * 1000.0 / len(need_cases)

    # 統計指標
    case1_n = sum(1 for r in geo_res if r["case"] == "CASE1")
    case2_n = sum(1 for r in geo_res if r["case"] == "CASE2")
    geo_fb_n = sum(1 for r in geo_res if r["used_fallback"])

    grid_times, geo_times = [], []
    grid_dc, geo_dc = [], []
    grid_em, geo_em = [], []
    grid_succ = geo_succ = 0
    unconstrained_diffs = []
    pos_diffs = []

    case1_dc_grid, case1_dc_geo = [], []

    for g, geo in zip(grid_res, geo_res):
        if g["feasible"] and geo["feasible"]:
            cg, cgeo = g["chosen"], geo["chosen"]
            grid_times.append(cg["t_total"])
            geo_times.append(cgeo["t_total"])
            grid_dc.append(cg["dc"])
            geo_dc.append(cgeo["dc"])
            grid_em.append(cg["em_total"])
            geo_em.append(cgeo["em_total"])
            if cg["m_arrive_ep"] >= 0.0 and cg["m_end_ep"] >= 0.0:
                grid_succ += 1
            if cgeo["m_arrive_ep"] >= 0.0 and cgeo["m_end_ep"] >= 0.0:
                geo_succ += 1
            pos_diffs.append(_dist(cg["rx"], cg["ry"], cgeo["rx"], cgeo["ry"]))
            unconstrained_diffs.append(cg["t_total"] - cgeo["t_total"])
            if geo["case"] == "CASE1" and not geo["used_fallback"]:
                case1_dc_grid.append(cg["dc"])
                case1_dc_geo.append(cgeo["dc"])

    n = len(grid_times)
    print(f"幾何情況分布：情況一 (MG 交圓) = {case1_n} 筆 ({case1_n/len(need_cases)*100:.1f}%) ｜ "
          f"情況二 (橢圓切點) = {case2_n} 筆 ({case2_n/len(need_cases)*100:.1f}%)")
    print(f"幾何法直接命中可行解: {len(need_cases) - geo_fb_n} 筆 ｜ 退回 1D 邊界保底: {geo_fb_n} 筆 ({geo_fb_n/len(need_cases)*100:.1f}%)")
    print("-" * 72)
    print(f"{'指標':<28} {'現有 17×17 網格':>18} {'幾何求解 (Apollonius)':>22}")
    print("-" * 72)
    print(f"{'平均單次求解耗時 (ms)':<26} {t_grid_ms:>18.4f} {t_geo_ms:>22.4f}")
    print(f"{'加速倍率':<28} {'1.00×':>18} {t_grid_ms / max(t_geo_ms, 1e-9):>21.2f}×")
    print(f"{'任務成功率 (%)':<27} {grid_succ/n*100:>17.1f}% {geo_succ/n*100:>21.1f}%")
    print(f"{'平均任務總時間 (s)':<27} {sum(grid_times)/n:>18.3f} {sum(geo_times)/n:>22.3f}")
    print(f"{'平均充電機飛行距離 (m)':<26} {sum(grid_dc)/n:>18.2f} {sum(geo_dc)/n:>22.2f}")
    print(f"{'平均任務機耗能 (EP)':<27} {sum(grid_em)/n:>18.2f} {sum(geo_em)/n:>22.2f}")
    print("-" * 72)
    print(f"兩法會合點距離差：平均 {sum(pos_diffs)/n:.2f} m ｜ 最大 {max(pos_diffs):.2f} m")
    print(f"總時間差 (網格 - 幾何)：平均 {sum(unconstrained_diffs)/n:+.3f} s ｜ "
          f"最大改善 {max(unconstrained_diffs):+.3f} s ｜ 最大落後 {min(unconstrained_diffs):+.3f} s")
    if case1_dc_grid:
        avg_g = sum(case1_dc_grid) / len(case1_dc_grid)
        avg_geo = sum(case1_dc_geo) / len(case1_dc_geo)
        print(f"情況一 (直接命中, {len(case1_dc_grid)} 筆) 充電機距離：網格 {avg_g:.2f} m vs. 幾何 {avg_geo:.2f} m "
              f"(省 {avg_g - avg_geo:+.2f} m, {(avg_g - avg_geo)/avg_g*100:+.1f}%)")


if __name__ == "__main__":
    main()
