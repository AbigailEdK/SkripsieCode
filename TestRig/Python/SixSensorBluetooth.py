import asyncio
import threading
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import matplotlib.animation as animation
from bleak import BleakClient, BleakScanner

# ----------------------------
# BLE setup
# ----------------------------
DEVICE_NAME = "ESP32S3_BLE"
CHARACTERISTIC_UUID = "abcd1234-5678-90ab-cdef-1234567890ab"
latest_message = None

def handle_notification(sender, data):
    global latest_message
    try:
        msg = data.decode("utf-8").strip()
        if msg.endswith("*"):
            msg = msg[:-1]  # remove trailing *
        latest_message = msg
    except Exception as e:
        print("Error decoding notification:", e)

async def find_device_by_name(name):
    devices = await BleakScanner.discover()
    for d in devices:
        if d.name == name:
            print(f"Found device {name} at {d.address}")
            return d.address
    return None

async def ble_main():
    ble_address = await find_device_by_name(DEVICE_NAME)
    if ble_address is None:
        print(f"Device {DEVICE_NAME} not found.")
        return
    async with BleakClient(ble_address) as client:
        if client.is_connected:
            print(f"Connected to {ble_address}")
            await client.start_notify(CHARACTERISTIC_UUID, handle_notification)
            while True:
                await asyncio.sleep(1)

def start_ble_loop():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    loop.run_until_complete(ble_main())

# ----------------------------
# Visualization setup
# ----------------------------
fs = 100.0
dt = 1.0/fs
alpha = 0.98

cube_definition = np.array([
    [-0.5, -0.5, -0.5],
    [+0.5, -0.5, -0.5],
    [+0.5, +0.5, -0.5],
    [-0.5, +0.5, -0.5],
    [-0.5, -0.5, +0.5],
    [+0.5, -0.5, +0.5],
    [+0.5, +0.5, +0.5],
    [-0.5, +0.5, +0.5]
])

faces = [
    [0,1,2,3], [4,5,6,7],
    [0,1,5,4], [2,3,7,6],
    [1,2,6,5], [4,7,3,0]
]

face_colors = ["blue", "red", "lightgray", "lightgray", "lightgray", "lightgray"]

def euler_to_quat(roll, pitch, yaw):
    cr, sr = np.cos(roll/2), np.sin(roll/2)
    cp, sp = np.cos(pitch/2), np.sin(pitch/2)
    cy, sy = np.cos(yaw/2), np.sin(yaw/2)
    return np.array([
        cr*cp*cy + sr*sp*sy,
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy
    ])

def quat_to_rotmat(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z - x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
    ])

fig = plt.figure()
ax = fig.add_subplot(111, projection="3d")
ax.set_xlim([-5,5]); ax.set_ylim([-5,5]); ax.set_zlim([-2,2])
ax.set_box_aspect([2,2,1])

# positions for 6 cubes in 2x3 grid
positions = [(-2,1,0), (0,1,0), (2,1,0), (-2,-1,0), (0,-1,0), (2,-1,0)]

# initialize six cubes
cubes = []
polys = []
for i in range(6):
    q0 = euler_to_quat(0,0,0)
    R = quat_to_rotmat(q0)
    cube = cube_definition @ R.T + positions[i]
    verts = [[cube[j] for j in face] for face in faces]
    poly = Poly3DCollection(verts, facecolors=face_colors, edgecolor="k", alpha=0.8)
    ax.add_collection3d(poly)
    polys.append(poly)
    cubes.append({'roll':0.0,'pitch':0.0,'yaw':0.0, 'pos':positions[i]})

# ----------------------------
# Data generator from BLE
# ----------------------------
def data_stream():
    global latest_message
    while True:
        if latest_message:
            try:
                values = list(map(float, latest_message.split(",")))
                if len(values) != 36:
                    continue
                quaternions = []
                for i in range(6):
                    ax_, ay_, az_, gx_, gy_, gz_ = values[i*6:(i+1)*6]
                    gx, gy, gz = np.deg2rad([gx_, gy_, gz_])
                    cubes[i]['roll']  += gx * dt
                    cubes[i]['pitch'] += gy * dt
                    cubes[i]['yaw']   += gz * dt
                    norm = np.linalg.norm([ax_, ay_, az_])
                    if norm > 1e-6:
                        axn, ayn, azn = ax_/norm, ay_/norm, az_/norm
                        acc_roll = np.arctan2(ayn, azn)
                        acc_pitch = np.arctan2(-axn, np.sqrt(ayn*ayn + azn*azn))
                        cubes[i]['roll']  = alpha*cubes[i]['roll']  + (1-alpha)*acc_roll
                        cubes[i]['pitch'] = alpha*cubes[i]['pitch'] + (1-alpha)*acc_pitch
                    q = euler_to_quat(cubes[i]['roll'], cubes[i]['pitch'], cubes[i]['yaw'])
                    quaternions.append(q)
                yield quaternions
            except Exception:
                pass
        else:
            yield [euler_to_quat(c['roll'], c['pitch'], c['yaw']) for c in cubes]

# ----------------------------
# Animation update
# ----------------------------
def update(quaternions):
    for i, q in enumerate(quaternions):
        R = quat_to_rotmat(q)
        cube = cube_definition @ R.T + np.array(cubes[i]['pos'])
        verts = [[cube[j] for j in face] for face in faces]
        polys[i].set_verts(verts)
        polys[i].set_facecolor(face_colors)
    return polys

ani = animation.FuncAnimation(
    fig, update, frames=data_stream,
    interval=1000/fs, blit=False, cache_frame_data=False
)

# ----------------------------
# Run everything
# ----------------------------
if __name__ == "__main__":
    ble_thread = threading.Thread(target=start_ble_loop, daemon=True)
    ble_thread.start()

    print("Starting visualization... Press Ctrl+C to exit.")
    try:
        plt.show()
    except KeyboardInterrupt:
        print("Exiting visualization...")
