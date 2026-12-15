"""SQLite 能量點數 (EP) 交易帳本模組 (Energy Points Ledger).

本模組負責記錄每次空中充電的完整交易生命週期，確保：
1. 能量守恆：充電機扣除量 = 任務機實收量 + 傳輸損耗量
2. 交易可追溯性：記錄起訖時間、狀態 (CHARGING / COMPLETED / ABORTED) 與中止原因
3. 防呆與冪等性：只有處於 CHARGING 狀態的交易才會累計點數，避免重複扣款
"""

import os
import sqlite3
import time
from typing import Any

DB_PATH = os.path.join(os.path.dirname(__file__), "uav_ledger.db")


# ==============================================================================
# 1. 資料庫連線與初始化 (Connection & Schema Setup)
# ==============================================================================
def get_conn() -> sqlite3.Connection:
    """建立 SQLite 連線並啟用 dict-like Row 存取。"""
    conn = sqlite3.connect(DB_PATH, check_same_thread=False)
    conn.row_factory = sqlite3.Row
    return conn


def init_db() -> None:
    """初始化交易紀錄資料表 (若尚未建立)。"""
    conn = get_conn()
    with conn:
        conn.execute(
            """
            CREATE TABLE IF NOT EXISTS transactions (
                tx_id TEXT PRIMARY KEY,
                charger_id TEXT NOT NULL,
                mission_id TEXT NOT NULL,
                start_ts REAL NOT NULL,
                end_ts REAL,
                charger_deducted_ep REAL NOT NULL DEFAULT 0.0,
                mission_added_ep REAL NOT NULL DEFAULT 0.0,
                loss_ep REAL NOT NULL DEFAULT 0.0,
                status TEXT NOT NULL,
                abort_reason TEXT
            )
            """
        )
    conn.close()


# ==============================================================================
# 2. 交易生命週期操作 (Transaction Lifecycle CRUD)
# ==============================================================================
def start_transaction(tx_id: str, charger_id: str, mission_id: str) -> None:
    """建立一筆新的充電交易紀錄，初始狀態為 CHARGING。"""
    conn = get_conn()
    with conn:
        conn.execute(
            """
            INSERT OR IGNORE INTO transactions
            (tx_id, charger_id, mission_id, start_ts, status)
            VALUES (?, ?, ?, ?, 'CHARGING')
            """,
            (tx_id, charger_id, mission_id, time.time()),
        )
    conn.close()


def record_tick(tx_id: str, deduct_ep: float, gain_ep: float, loss_ep: float) -> None:
    """逐秒累計該筆交易的扣除點數、實收點數與傳輸損耗。"""
    conn = get_conn()
    with conn:
        conn.execute(
            """
            UPDATE transactions
            SET charger_deducted_ep = ROUND(charger_deducted_ep + ?, 2),
                mission_added_ep = ROUND(mission_added_ep + ?, 2),
                loss_ep = ROUND(loss_ep + ?, 2)
            WHERE tx_id = ? AND status = 'CHARGING'
            """,
            (deduct_ep, gain_ep, loss_ep, tx_id),
        )
    conn.close()


def finish_transaction(tx_id: str, status: str, reason: str | None = None) -> None:
    """結算交易並寫入結束時間與最終狀態 (COMPLETED 或 ABORTED)。"""
    conn = get_conn()
    with conn:
        conn.execute(
            """
            UPDATE transactions
            SET end_ts = ?, status = ?, abort_reason = ?
            WHERE tx_id = ? AND status = 'CHARGING'
            """,
            (time.time(), status, reason, tx_id),
        )
    conn.close()


# ==============================================================================
# 3. 查詢與重置工具 (Query & Reset)
# ==============================================================================
def list_transactions(limit: int = 20) -> list[dict[str, Any]]:
    """依時間倒序查詢最近的交易紀錄。"""
    conn = get_conn()
    rows = conn.execute(
        "SELECT * FROM transactions ORDER BY start_ts DESC LIMIT ?", (limit,)
    ).fetchall()
    conn.close()
    return [dict(r) for r in rows]


def clear_transactions() -> None:
    """清空所有歷史交易紀錄 (供重置模擬使用)。"""
    conn = get_conn()
    with conn:
        conn.execute("DELETE FROM transactions")
    conn.close()
