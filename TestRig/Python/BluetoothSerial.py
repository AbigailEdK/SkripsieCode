import asyncio
from bleak import BleakClient, BleakScanner

DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"

def handle_notification(sender, data: bytes):
    """
    Called whenever the BLE characteristic sends a notification.
    Prints all floats in one continuous line.
    """
    try:
        s = data.decode('utf-8').strip()
        floats = [float(x) for x in s.split(',') if x]

        # Convert each float to string and join without brackets
        line = ' '.join(f"{f}" for f in floats)
        print(line, end=' ')  # space between chunks, no newline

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
