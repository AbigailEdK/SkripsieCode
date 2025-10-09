# ble_utils_async.py
import asyncio
from bleak import BleakClient, BleakScanner
import struct

# Constants
DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"
WRITE_CHAR_UUID = "abcd5678-1234-90ab-cdef-1234567890ab"

CHUNK_SIZE = 4  # values per packet
BYTES_PER_VALUE = 2
CHUNK_BYTES = CHUNK_SIZE * BYTES_PER_VALUE

# Queue for full hand frames
hand_frame_queue = asyncio.Queue()
full_frame_length = 24  # 24 values = full frame
ble_client = None

packet_queue = asyncio.Queue()

# Temporary buffer to accumulate incoming packets
hand_frame_buffer = []

# -------------------------
# Notification callback
# -------------------------
def handle_notification(sender, data: bytes):
    values = struct.unpack('<' + 'h'*CHUNK_SIZE, data)
    quats = [v / 32767.0 for v in values]
    # print(f"Received packet: {quats}")  # <-- DEBUG: see incoming packets
    asyncio.get_event_loop().call_soon_threadsafe(packet_queue.put_nowait, quats)




# -------------------------
# Async helpers
# -------------------------
async def get_full_hand_frame_async():
    frame = []
    while len(frame) < full_frame_length:
        packet = await packet_queue.get()
        frame.extend(packet)
    return frame[:full_frame_length]

async def find_device_by_name(name: str):
    devices = await BleakScanner.discover()
    for d in devices:
        if d.name == name:
            return d.address
    return None

async def connect_ble(device_name=DEVICE_NAME, uuid=CHARACTERISTIC_UUID):
    global ble_client
    address = await find_device_by_name(device_name)
    if address is None:
        print(f"Device {device_name} not found.")
        return False

    ble_client = BleakClient(address)
    await ble_client.connect()
    if ble_client.is_connected:
        print(f"Connected to {address}")
        # Start notifications
        await ble_client.start_notify(uuid, handle_notification)
        print("Notifications started")
        return True
    return False


async def disconnect_ble(uuid=CHARACTERISTIC_UUID):
    global ble_client
    if ble_client and ble_client.is_connected:
        await ble_client.stop_notify(uuid)
        await ble_client.disconnect()
        print("Disconnected BLE")
        ble_client = None

async def send_command(command: str, uuid=WRITE_CHAR_UUID):
    global ble_client
    if ble_client is None or not ble_client.is_connected:
        print("BLE client not connected!")
        return False
    try:
        await ble_client.write_gatt_char(uuid, command.encode('utf-8'))
        # print(f"Command sent: {command}")  # optional: comment out to avoid blocking
        return True
    except Exception as e:
        print(f"Error sending command: {e}")
        return False
