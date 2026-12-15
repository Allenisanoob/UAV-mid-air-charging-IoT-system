"""任務機 M01 獨立 BLE GATT Client 單測腳本 (Challenge-Response).

用法：
  python mission_m01/test_ble_client.py          # 正常合法金鑰測試
  python mission_m01/test_ble_client.py --fake   # 模擬偽造簽章測試 (應被拒絕)
"""

import argparse
import asyncio
import os
import sys
from bleak import BleakClient, BleakScanner

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from shared.protocol import (
    BLE_CHALLENGE_CHAR_UUID,
    BLE_DEVICE_NAME,
    BLE_RESPONSE_CHAR_UUID,
    BLE_SERVICE_UUID,
    BLE_STATUS_CHAR_UUID,
    compute_hmac,
)


async def run_auth(fake: bool = False) -> None:
    print(f"[BLE Client] Scanning for '{BLE_DEVICE_NAME}'...")
    device = await BleakScanner.find_device_by_filter(
        lambda d, ad: (d.name or "") == BLE_DEVICE_NAME
        or BLE_SERVICE_UUID.lower() in [u.lower() for u in (ad.service_uuids or [])],
        timeout=12.0,
    )
    if not device:
        print("[BLE Client] Charger not found! Make sure test_ble_server.py is running.")
        return

    print(f"[BLE Client] Found {device.name} ({device.address}), connecting...")
    async with BleakClient(device) as client:
        nonce_bytes = await client.read_gatt_char(BLE_CHALLENGE_CHAR_UUID)
        nonce = nonce_bytes.decode("utf-8")
        print(f"[BLE Client] Got Nonce: {nonce}")

        sig = "0000deadbeef0000" if fake else compute_hmac(nonce, "M01")
        payload = f"M01:{sig}".encode("utf-8")
        await client.write_gatt_char(BLE_RESPONSE_CHAR_UUID, payload, response=True)
        print(f"[BLE Client] Sent Response: M01:{sig}")

        status = (await client.read_gatt_char(BLE_STATUS_CHAR_UUID)).decode("utf-8")
        print(f"[BLE Client] Auth Result -> {status}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--fake", action="store_true", help="Send invalid signature to test rejection")
    args = parser.parse_args()
    asyncio.run(run_auth(fake=args.fake))
