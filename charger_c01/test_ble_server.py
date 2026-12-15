"""充電機 C01 獨立 BLE GATT Server 單測腳本 (Challenge-Response).

流程：
1. 廣播名為 UAV-C01-CHARGER 的 GATT Service
2. 當 M01 讀取 Challenge Characteristic 時，產生新的隨機 Nonce
3. 當 M01 寫入 Response Characteristic (<node_id>:<hmac>) 時，驗證 HMAC 簽章
4. 更新 Status Characteristic 為 VERIFIED 或 REJECTED
"""

import asyncio
import os
import sys
from bless import (
    BlessGATTCharacteristic,
    BlessServer,
    GATTAttributePermissions,
    GATTCharacteristicProperties,
)

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from shared.protocol import (
    BLE_CHALLENGE_CHAR_UUID,
    BLE_DEVICE_NAME,
    BLE_RESPONSE_CHAR_UUID,
    BLE_SERVICE_UUID,
    BLE_STATUS_CHAR_UUID,
    generate_nonce,
    verify_hmac,
)


class ChallengeState:
    def __init__(self) -> None:
        self.current_nonce = generate_nonce()
        self.status = "PENDING"


state = ChallengeState()


def read_request(characteristic: BlessGATTCharacteristic, **kwargs) -> bytearray:
    uuid = characteristic.uuid.lower()
    if uuid == BLE_CHALLENGE_CHAR_UUID.lower():
        state.current_nonce = generate_nonce()
        state.status = "PENDING"
        print(f"[BLE Server] Issued new Challenge Nonce: {state.current_nonce}")
        return bytearray(state.current_nonce.encode("utf-8"))
    if uuid == BLE_STATUS_CHAR_UUID.lower():
        return bytearray(state.status.encode("utf-8"))
    return bytearray()


def write_request(characteristic: BlessGATTCharacteristic, value: bytearray, **kwargs) -> None:
    if characteristic.uuid.lower() != BLE_RESPONSE_CHAR_UUID.lower():
        return
    text = value.decode("utf-8", errors="ignore").strip()
    print(f"[BLE Server] Received Response: {text}")
    try:
        node_id, sig = text.split(":", 1)
    except ValueError:
        state.status = "REJECTED"
        print("[BLE Server] Malformed response -> REJECTED")
        return

    if verify_hmac(state.current_nonce, node_id, sig):
        state.status = "VERIFIED"
        print(f"[BLE Server] {node_id} HMAC valid -> VERIFIED!")
    else:
        state.status = "REJECTED"
        print(f"[BLE Server] {node_id} HMAC invalid -> REJECTED!")


async def main() -> None:
    loop = asyncio.get_running_loop()
    server = BlessServer(name=BLE_DEVICE_NAME, loop=loop)
    server.read_request_func = read_request
    server.write_request_func = write_request

    await server.add_new_service(BLE_SERVICE_UUID)
    await server.add_new_characteristic(
        BLE_SERVICE_UUID,
        BLE_CHALLENGE_CHAR_UUID,
        GATTCharacteristicProperties.read,
        None,
        GATTAttributePermissions.readable,
    )
    await server.add_new_characteristic(
        BLE_SERVICE_UUID,
        BLE_RESPONSE_CHAR_UUID,
        GATTCharacteristicProperties.write | GATTCharacteristicProperties.write_without_response,
        None,
        GATTAttributePermissions.writeable,
    )
    await server.add_new_characteristic(
        BLE_SERVICE_UUID,
        BLE_STATUS_CHAR_UUID,
        GATTCharacteristicProperties.read,
        None,
        GATTAttributePermissions.readable,
    )

    await server.start()
    print(f"[BLE Server] Advertising as '{BLE_DEVICE_NAME}' (Ctrl+C to stop)...")
    try:
        while True:
            await asyncio.sleep(1.0)
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    finally:
        await server.stop()


if __name__ == "__main__":
    asyncio.run(main())
