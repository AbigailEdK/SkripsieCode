import asyncio
import struct
from collections import deque
from bleak import BleakClient, BleakScanner

DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"

CHUNK_SIZE = 12  # 12 values per packet
BYTES_PER_VALUE = 2
CHUNK_BYTES = CHUNK_SIZE * BYTES_PER_VALUE  # 24 bytes per packet

# For reassembling packets
packet_buffer = []
full_frame_size = 24  # We want 24 total values

def handle_notification(sender, data: bytes):
    global packet_buffer
    
    try:
        if len(data) != CHUNK_BYTES:
            print(f"Unexpected data length: {len(data)} (expected {CHUNK_BYTES})")
            return

        # Unpack 12 int16 values
        values = struct.unpack('<' + 'h'*CHUNK_SIZE, data)
        
        # Add to buffer
        packet_buffer.extend(values)
        
        # If we have a full frame (24 values), process it
        if len(packet_buffer) >= full_frame_size:
            frame = packet_buffer[:full_frame_size]
            packet_buffer = packet_buffer[full_frame_size:]  # Keep any extra
            
            # Convert to floats and display
            quats = [v / 32767.0 for v in frame]
            
            print("=== FULL FRAME RECEIVED ===")
            for i in range(6):  # 6 quaternions
                q = quats[i*4:(i+1)*4]
                print(f"Q{i+1}: {q}")
            print("===========================")
            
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