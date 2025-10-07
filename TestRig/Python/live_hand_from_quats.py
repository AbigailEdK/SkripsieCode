import asyncio
from bleak import BleakClient, BleakScanner

DEVICE_NAME = "ESP32S3_BLE"  # change if needed
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"  # replace with your UUID

async def handle_notification(sender: int, data: bytearray):
    print(f"Received {len(data)} bytes: {list(data)}")

async def main():
    # Scan for your device
    print("Scanning for device...")
    device = None
    devices = await BleakScanner.discover()
    for d in devices:
        if d.name == DEVICE_NAME:
            device = d
            break

    if not device:
        print(f"Device {DEVICE_NAME} not found")
        return

    async with BleakClient(device) as client:
        print("Connected!")

        # Request a larger MTU (default is 23 → 20 bytes payload)
        try:
            mtu = await client.exchange_mtu(100)  # ask for 100 bytes
            print(f"Negotiated MTU: {mtu}")
        except Exception as e:
            print(f"MTU negotiation not supported: {e}")

        # Start notifications
        await client.start_notify(CHARACTERISTIC_UUID, handle_notification)
        print("Listening for notifications... Press Ctrl+C to quit.")

        # Keep script alive
        while True:
            await asyncio.sleep(1)

if __name__ == "__main__":
    asyncio.run(main())
