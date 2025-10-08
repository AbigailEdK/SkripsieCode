# ble_utils.py
import asyncio
from bleak import BleakClient, BleakScanner
import threading
import struct
from collections import deque

hand_frame_queue = deque()

DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"
WRITE_CHAR_UUID = "abcd5678-1234-90ab-cdef-1234567890ab"

# Updated for 12 values per packet (not 24)
CHUNK_SIZE = 12  # Now 12 values per packet (half of original)
BYTES_PER_VALUE = 2
CHUNK_BYTES = CHUNK_SIZE * BYTES_PER_VALUE  # 24 bytes per packet

# For reassembling two packets into one frame
packet_buffer = []
expected_packets_per_frame = 2  # We expect 2 packets of 12 values to make 24 total values

hand_frame_lock = threading.Lock()
full_frame_length = 24

# Statistics for debugging
packet_count = 0

# Global client for persistent connection
ble_client = None

def handle_notification(sender, data: bytes):
    global packet_buffer, packet_count
    
    try:
        # Check if we received the correct packet size (12 values = 24 bytes)
        if len(data) != CHUNK_BYTES:
            print(f"Unexpected packet size: {len(data)} bytes, expected {CHUNK_BYTES}")
            return

        # Unpack 12 int16 values
        values = struct.unpack('<' + 'h'*CHUNK_SIZE, data)
        quats = [v / 32767.0 for v in values]

        # Add to packet buffer
        with hand_frame_lock:
            packet_buffer.extend(quats)
            packet_count += 1
            
            # When we have 2 packets (24 values), push to queue and clear buffer
            if len(packet_buffer) >= full_frame_length:
                frame = packet_buffer[:full_frame_length]
                hand_frame_queue.append(frame)
                packet_buffer = packet_buffer[full_frame_length:]  # Keep any extra data
                
            # Print stats every 50 packets for monitoring
            if packet_count % 50 == 0:
                print(f"BLE Stats: {packet_count} packets received, {len(hand_frame_queue)} frames queued")

    except Exception as e:
        print("Notification error:", e)

def get_full_hand_frame():
    """Return a full hand frame if available, else None."""
    with hand_frame_lock:
        if hand_frame_queue:
            return hand_frame_queue.popleft()
        else:
            return None

async def get_full_hand_frame_async():
    """Async version to get full hand frame."""
    while True:
        with hand_frame_lock:
            if hand_frame_queue:
                frame = hand_frame_queue.popleft()
                return frame
        await asyncio.sleep(0.001)  # Small sleep to prevent busy waiting

async def find_device_by_name(name: str):
    """Find BLE device by name."""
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
    global ble_client, packet_count, packet_buffer
    if ble_client and ble_client.is_connected:
        await ble_client.stop_notify(uuid)
        await ble_client.disconnect()
        print("Disconnected BLE")
        ble_client = None
        packet_count = 0
        packet_buffer.clear()
        hand_frame_queue.clear()

async def send_command(command: str, uuid=WRITE_CHAR_UUID):
    """Send a command over BLE using persistent client."""
    global ble_client
    if ble_client is None or not ble_client.is_connected:
        print("BLE client not connected!")
        return False
    try:
        # Don't send empty commands to avoid ESP32 "Unknown command" issues
        if not command or command.strip() == "":
            print("Warning: Attempted to send empty command")
            return False
            
        await ble_client.write_gatt_char(uuid, command.encode('utf-8'))
        print(f"Command sent: {command}")
        return True
    except Exception as e:
        print(f"Error sending command: {e}")
        return False

def get_queue_size():
    """Get the current number of frames in the queue."""
    with hand_frame_lock:
        return len(hand_frame_queue)

def get_packet_stats():
    """Get packet statistics."""
    with hand_frame_lock:
        return {
            'total_packets': packet_count,
            'queued_frames': len(hand_frame_queue),
            'buffer_size': len(packet_buffer)
        }

def clear_queues():
    """Clear all queues and buffers."""
    global packet_buffer, packet_count
    with hand_frame_lock:
        hand_frame_queue.clear()
        packet_buffer.clear()
        packet_count = 0