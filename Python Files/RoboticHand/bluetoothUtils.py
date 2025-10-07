# ble_utils.py
import asyncio
from bleak import BleakClient, BleakScanner
import threading
import struct

DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"
WRITE_CHAR_UUID = "abcd5678-1234-90ab-cdef-1234567890ab"

CHUNK_SIZE = 24  # 6 quaternions (4 values each)
BYTES_PER_VALUE = 2
CHUNK_BYTES = CHUNK_SIZE * BYTES_PER_VALUE  # 48 bytes total

hand_frame_lock = threading.Lock()
hand_frame_buffer = []

full_frame_length = 24

# Global client for persistent connection
ble_client = None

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
    
    # Append to global buffer
    global hand_frame_buffer        
    with hand_frame_lock:
        hand_frame_buffer.extend(quats)


def get_full_hand_frame():
    """Return a full hand frame if available, else None."""
    global hand_frame_buffer
    with hand_frame_lock:
        if len(hand_frame_buffer) >= full_frame_length:
            frame = hand_frame_buffer[:full_frame_length]
            hand_frame_buffer = hand_frame_buffer[full_frame_length:]
            return frame
        else:
            return None

async def get_full_hand_frame_async():
    """Async version to await until a full frame is available."""
    while True:
        frame = get_full_hand_frame()
        if frame is not None:
            return frame
        await asyncio.sleep(0.001)

async def find_device_by_name(name: str):
    devices = await BleakScanner.discover()
    for d in devices:
        if d.name == name:
            return d.address
    return None

async def connect_ble(device_name=DEVICE_NAME, uuid=CHARACTERISTIC_UUID):
    """Persistent BLE connection."""
    global ble_client
    address = await find_device_by_name(device_name)
    if address is None:
        print(f"Device {device_name} not found.")
        return False

    ble_client = BleakClient(address)
    await ble_client.connect()
    if ble_client.is_connected:
        print(f"Connected to {address}")
        await ble_client.start_notify(uuid, handle_notification)
        return True
    return False

async def disconnect_ble(uuid=CHARACTERISTIC_UUID):
    """Disconnect BLE client."""
    global ble_client
    if ble_client and ble_client.is_connected:
        await ble_client.stop_notify(uuid)
        await ble_client.disconnect()
        print("Disconnected BLE")
        ble_client = None

async def send_command(command: str, uuid=WRITE_CHAR_UUID):
    """Send a command over BLE using persistent client."""
    global ble_client
    if ble_client is None or not ble_client.is_connected:
        print("BLE client not connected!")
        return False
    try:
        await ble_client.write_gatt_char(uuid, command.encode('utf-8'))
        print(f"Command sent: {command}")
        return True
    except Exception as e:
        print(f"Error sending command: {e}")
        return False