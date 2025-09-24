import asyncio
from bleak import BleakClient, BleakScanner

# BLE device name advertised by your ESP32
DEVICE_NAME = "ESP32S3_BLE"

# UUID of the characteristic your ESP32 is notifying on
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"

def handle_notification(sender, data):
    """Called whenever the BLE characteristic sends a notification."""
    try:
        message = data.decode('utf-8').strip()
        print(f"{message}")
        return message
    except Exception as e:
        print("Error decoding notification:", e)

async def find_device_by_name(name):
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
        print(f"Device {DEVICE_NAME} not found. Make sure it is advertising.")
        return

    async with BleakClient(ble_address, timeout=10.0) as client:
        if client.is_connected:
            print(f"Connected to {ble_address}")

            # Start notification handler before ESP32 starts sending data
            await client.start_notify(CHARACTERISTIC_UUID, handle_notification)

            # Short delay to ensure subscription is active
            await asyncio.sleep(0.5)

            print("Receiving notifications... Press Ctrl+C to exit.")
            try:
                while True:
                    await asyncio.sleep(1)
            except KeyboardInterrupt:
                print("\nStopping notifications...")
            finally:
                await client.stop_notify(CHARACTERISTIC_UUID)
                print("Disconnected")

if __name__ == "__main__":
    asyncio.run(main())
