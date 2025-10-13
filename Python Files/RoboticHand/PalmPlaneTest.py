import asyncio
import threading
import time
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from bluetoothUtils import connect_ble, get_full_hand_frame_async, send_command, disconnect_ble
from hand import Hand
from scipy.spatial.transform import Rotation as R
from matplotlib.animation import FuncAnimation

# --------------------------------------
# Shared data between threads
# --------------------------------------
latest_euler = None
euler_lock = threading.Lock()
smoothed_euler = None
alpha = 0.1       # smoothing factor
deadband = 0.01   # radians

# --------------------------------------
# BLE event loop in separate thread
# --------------------------------------
def ble_thread():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)

    async def ble_main():
        global latest_euler
        # Connect to BLE device
        if not await connect_ble():
            print("BLE connection failed")
            return

        hand = Hand(100)  # sample rate

        # Start calibration / polling
        await send_command("CALIB1")

        try:
            while True:
                frame = await get_full_hand_frame_async()
                if frame is not None:
                    # Update hand
                    hand._process_packet(frame)
                    euler = R.from_quat(hand.palmQuat_CalibratedFrame).as_euler('xyz', degrees=False)
                    with euler_lock:
                        latest_euler = euler.copy()
                await asyncio.sleep(0.001)
        except asyncio.CancelledError:
            pass
        finally:
            await send_command("CALIB1")
            await disconnect_ble()

    loop.run_until_complete(ble_main())

# Start BLE in a daemon thread
t = threading.Thread(target=ble_thread, daemon=True)
t.start()

# --------------------------------------
# Matplotlib 3D plane setup
# --------------------------------------
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

plane_vertices = np.array([
    [-0.5, -0.5, 0],
    [0.5, -0.5, 0],
    [0.5, 0.5, 0],
    [-0.5, 0.5, 0],
    [-0.5, -0.5, 0]  # close the loop
])

plane_plot, = ax.plot([], [], [], 'b-')

ax.set_xlim([-1, 1])
ax.set_ylim([-1, 1])
ax.set_zlim([-1, 1])
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.set_title("Hand-controlled Plane (Euler)")

# --------------------------------------
# Update function for animation
# --------------------------------------
def update_plane(frame_num):
    global smoothed_euler
    with euler_lock:
        euler = latest_euler.copy() if latest_euler is not None else None

    if euler is not None:
        if smoothed_euler is None:
            smoothed_euler = euler
        else:
            delta = euler - smoothed_euler
            delta[np.abs(delta) < deadband] = 0
            smoothed_euler += alpha * delta

        rot = R.from_euler('xyz', smoothed_euler)
        rotated_vertices = rot.apply(plane_vertices)

        plane_plot.set_data(rotated_vertices[:, 0], rotated_vertices[:, 1])
        plane_plot.set_3d_properties(rotated_vertices[:, 2])

    return plane_plot,

# --------------------------------------
# Run animation
# --------------------------------------
ani = FuncAnimation(fig, update_plane, interval=20)
plt.show()
