import asyncio
import csv
from bleak import BleakClient, BleakScanner
from datetime import datetime

DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"
RECORD_SECONDS = 10  # Duration to record in seconds

# This will store all complete bursts of 39 values
recorded_data = []

# Temporary buffer to accumulate chunks
buffer = []

def handle_notification(sender, data: bytes):
    """
    Called whenever the BLE characteristic sends a notification.
    Accumulates chunks until we have 39 values, then appends to recorded_data.
    """
    global buffer
    try:
        s = data.decode('utf-8').strip()
        floats = [float(x) for x in s.split(',') if x]

        buffer.extend(floats)

        # Once we have 39 values, store them as a row and reset buffer
        while len(buffer) >= 39:
            complete_burst = buffer[:39]
            recorded_data.append(complete_burst)
            buffer = buffer[39:]  # Keep leftover values (if any) for next row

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

            print(f"Recording data for {RECORD_SECONDS} seconds...")
            await asyncio.sleep(RECORD_SECONDS)

            await client.stop_notify(CHARACTERISTIC_UUID)
            print("Recording complete. Disconnecting...")

    # Export to CSV
    filename = f"ble_record.csv"
    with open(filename, mode='w', newline='') as f:
        writer = csv.writer(f)
        writer.writerows(recorded_data)
    print(f"Data saved to {filename}, total rows: {len(recorded_data)}")

if __name__ == "__main__":
    asyncio.run(main())
