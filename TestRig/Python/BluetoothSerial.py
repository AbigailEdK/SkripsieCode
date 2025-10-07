import asyncio
import struct
from bleak import BleakClient, BleakScanner

DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"

CHUNK_SIZE = 24  # 6 quaternions (4 values each)
BYTES_PER_VALUE = 2
CHUNK_BYTES = CHUNK_SIZE * BYTES_PER_VALUE  # 48 bytes total

def handle_notification(sender, data: bytes):
    """
    Called whenever the BLE characteristic sends a notification.
    Unpacks 24 int16_t values, rescales them back to floats in [-1, 1].
    """
    try:
        if len(data) != CHUNK_BYTES:
            print(f"Unexpected data length: {len(data)} (expected {CHUNK_BYTES})")
            return

        # '<' = little-endian, 'h' = int16_t
        values = struct.unpack('<' + 'h'*CHUNK_SIZE, data)

        # Convert back to floats
        quats = [v / 32767.0 for v in values]

        # Print neatly, 6 quaternions of 4 values each
        for i in range(6):
            q = quats[i*4:(i+1)*4]
            print(f"Q{i+1}: {q}")
        print()  # newline between chunks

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
            await client.start_notify(CHARACTERISTIC_UUID, handle_notification)

            print("Receiving continuous notifications... Press Ctrl+C to exit.")
            try:
                while True:
                    await asyncio.sleep(0.1)
            except KeyboardInterrupt:
                print("\nStopping notifications...")
            finally:
                await client.stop_notify(CHARACTERISTIC_UUID)
                print("Disconnected")

if __name__ == "__main__":
    asyncio.run(main())
