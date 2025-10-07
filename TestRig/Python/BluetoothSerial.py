import asyncio
import struct
from bleak import BleakClient, BleakScanner

DEVICE_NAME = "ESP32S3_BLE"
NOTIFY_CHAR_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"  # Your notify UUID
WRITE_CHAR_UUID = "abcd1234-5678-90ab-cdef-1234567890ac"   # Your write UUID

CHUNK_SIZE = 24
BYTES_PER_VALUE = 2
CHUNK_BYTES = CHUNK_SIZE * BYTES_PER_VALUE

def handle_notification(sender, data: bytes):
    """Handle incoming BLE notifications"""
    try:
        if len(data) != CHUNK_BYTES:
            print(f"Unexpected data length: {len(data)} (expected {CHUNK_BYTES})")
            return

        values = struct.unpack('<' + 'h'*CHUNK_SIZE, data)
        quats = [v / 32767.0 for v in values]

        for i in range(6):
            q = quats[i*4:(i+1)*4]
            print(f"Q{i+1}: {q}")
        print()

    except Exception as e:
        print("Error decoding notification:", e)

async def find_device_by_name(name: str):
    print("Scanning for BLE devices...")
    devices = await BleakScanner.discover()
    for d in devices:
        print(f"{d.address} - {d.name}")
        if d.name == name:
            print(f"Found device {name} at {d.address}")
            return d.address
    return None

async def main():
    ble_address = await find_device_by_name(DEVICE_NAME)
    if ble_address is None:
        print(f"Device {DEVICE_NAME} not found.")
        return

    async with BleakClient(ble_address, timeout=10.0) as client:
        if client.is_connected:
            print(f"Connected to {ble_address}")
            
            # ONLY subscribe to notifications, don't write anything
            await client.start_notify(NOTIFY_CHAR_UUID, handle_notification)
            
            print("Receiving data... Press Ctrl+C to exit.")
            try:
                while True:
                    await asyncio.sleep(0.1)
            except KeyboardInterrupt:
                print("\nStopping notifications...")
            finally:
                await client.stop_notify(NOTIFY_CHAR_UUID)
                await client.disconnect()
                print("Disconnected")

if __name__ == "__main__":
    asyncio.run(main())

