"""
Live hand animation from ESP32 quaternions over BLE using Matplotlib.
"""

import asyncio
import struct
from collections import deque
from bleak import BleakClient, BleakScanner
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.spatial.transform import Rotation as R

# ----------------------------
# BLE setup
# ----------------------------
DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"
CHUNK_SIZE = 24  # 6 quaternions of 4 values each
BYTES_PER_VALUE = 2
CHUNK_BYTES = CHUNK_SIZE * BYTES_PER_VALUE

# Store latest quaternions in a thread-safe deque
latest_quats = deque(maxlen=1)

def handle_notification(sender, data: bytes):
    """Process incoming BLE data and store latest quaternions."""
    if len(data) != CHUNK_BYTES:
        print(f"Unexpected data length: {len(data)} (expected {CHUNK_BYTES})")
        return

    values = struct.unpack('<' + 'h'*CHUNK_SIZE, data)
    quats = [v / 32767.0 for v in values]  # normalize
    quaternions = [quats[i*4:(i+1)*4] for i in range(6)]
    latest_quats.append(quaternions)

async def find_device_by_name(name: str):
    print("Scanning for BLE devices...")
    devices = await BleakScanner.discover()
    for d in devices:
        if d.name == name:
            print(f"Found device {name} at {d.address}")
            return d.address
    return None

async def ble_task():
    """Connect to BLE device and subscribe to notifications."""
    ble_address = await find_device_by_name(DEVICE_NAME)
    if ble_address is None:
        print(f"Device {DEVICE_NAME} not found.")
        return

    async with BleakClient(ble_address, timeout=10.0) as client:
        if client.is_connected:
            print(f"Connected to {ble_address}")
            await client.start_notify(CHARACTERISTIC_UUID, handle_notification)
            try:
                while True:
                    await asyncio.sleep(0.1)
            except asyncio.CancelledError:
                await client.stop_notify(CHARACTERISTIC_UUID)
                print("Disconnected")

# ----------------------------
# Matplotlib 3D setup
# ----------------------------
fig = plt.figure()
ax = fig.add_subplot(111, projection="3d")
ax.set_xlim([-0.5, 0.5])
ax.set_ylim([-0.5, 0.5])
ax.set_zlim([-0.5, 0.5])
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_title("Live Hand Animation (ESP32 Quats)")

# Wrist + 5 fingertips (thumb, index, middle, ring, pinky)
lines = []
for _ in range(5):
    line, = ax.plot([], [], [], "o-", lw=2, color="blue")
    lines.append(line)

# ----------------------------
# Animation update function
# ----------------------------
def update(frame):
    if not latest_quats:
        return lines  # No data yet

    quaternions = latest_quats[-1]  # latest set
    wrist = [0, 0, 0]  # origin for simplicity

    for i, q in enumerate(quaternions[1:6]):  # skip first if it's a "palm" quat
        # Rotate a unit vector along y-axis to represent finger
        vec = R.from_quat(q).apply([0, 0.1, 0])  # small offset
        tip = [wrist[j] + vec[j] for j in range(3)]
        lines[i].set_data([wrist[0], tip[0]], [wrist[1], tip[1]])
        lines[i].set_3d_properties([wrist[2], tip[2]])

    return lines

ani = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)

# ----------------------------
# Run BLE + Matplotlib
# ----------------------------
async def main():
    task = asyncio.create_task(ble_task())
    plt.show()  # blocks until window is closed
    task.cancel()
    try:
        await task
    except asyncio.CancelledError:
        pass

if __name__ == "__main__":
    asyncio.run(main())
