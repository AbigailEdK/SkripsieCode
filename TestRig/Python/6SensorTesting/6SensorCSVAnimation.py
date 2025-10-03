import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from ahrs.filters import Madgwick
import csv

# --- Parameters ---
CSV_FILE = "ble_record.csv"  # replace with your CSV file path
FINGER_LENGTH = 0.05  # arbitrary finger length
FPS = 20  # animation speed

# --- Functions ---
def quat_to_rot_matrix(q):
    """Convert quaternion [w,x,y,z] to 3x3 rotation matrix"""
    w, x, y, z = q
    R = np.array([
        [1-2*y**2-2*z**2, 2*x*y-2*z*w,   2*x*z+2*y*w],
        [2*x*y+2*z*w,     1-2*x**2-2*z**2, 2*y*z-2*x*w],
        [2*x*z-2*y*w,     2*y*z+2*x*w,   1-2*x**2-2*y**2]
    ])
    return R

def compute_hand_positions(row):
    """Compute palm and fingertip positions from 39-value row using Madgwick AHRS."""
    if len(row) != 39:
        raise ValueError("Row must have 39 values")

    # Convert entire row to float
    row = np.array(row, dtype=float)

    # --- Palm (with magnetometer) ---
    palm_acc = row[0:3]
    palm_gyro = row[3:6]
    palm_mag = row[6:9]

    palm_filter = Madgwick()
    q_init = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)  # initial quaternion as float
    palm_q = palm_filter.updateMARG(q_init, palm_gyro, palm_acc, palm_mag)
    R_palm = quat_to_rot_matrix(palm_q)
    palm_pos = np.array([0.0, 0.0, 0.0])

    # --- Fingers (IMU-only) ---
    fingertips = []
    for i in range(5):
        finger_data = row[9+i*6:15+i*6]
        finger_acc = finger_data[:3]
        finger_gyro = finger_data[3:6]

        finger_filter = Madgwick()
        q_init_finger = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
        finger_q = finger_filter.updateIMU(q_init_finger, finger_gyro, finger_acc)

        R_finger = quat_to_rot_matrix(finger_q)
        tip_local = np.array([0.0, 0.0, FINGER_LENGTH], dtype=float)
        tip_global = palm_pos + R_palm @ R_finger @ tip_local
        fingertips.append(tip_global)

    return palm_pos, np.array(fingertips)


# --- Load CSV ---
data_rows = []
with open(CSV_FILE, newline='') as f:
    reader = csv.reader(f)
    for row in reader:
        data_rows.append([float(v) for v in row])

# --- Set up plot ---
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_xlim([-0.1,0.1])
ax.set_ylim([-0.1,0.1])
ax.set_zlim([0,0.15])
ax.set_xlabel('X'); ax.set_ylabel('Y'); ax.set_zlabel('Z')
ax.set_title("Hand Animation from CSV")

# Initial positions
palm_pos, fingertips = compute_hand_positions(data_rows[0])
palm_scatter = ax.scatter(*palm_pos, color='blue', s=100)
finger_scatter = ax.scatter(fingertips[:,0], fingertips[:,1], fingertips[:,2], color='red', s=50)
lines = [ax.plot([palm_pos[0], tip[0]],
                 [palm_pos[1], tip[1]],
                 [palm_pos[2], tip[2]], 'k-')[0] for tip in fingertips]

# --- Animation update ---
frame_idx = 0
def update(frame):
    global frame_idx
    row = data_rows[frame_idx]
    palm_pos, fingertips = compute_hand_positions(row)
    finger_scatter._offsets3d = (fingertips[:,0], fingertips[:,1], fingertips[:,2])
    for i, tip in enumerate(fingertips):
        lines[i].set_data([palm_pos[0], tip[0]], [palm_pos[1], tip[1]])
        lines[i].set_3d_properties([palm_pos[2], tip[2]])
    frame_idx = (frame_idx + 1) % len(data_rows)
    return finger_scatter, *lines

ani = FuncAnimation(fig, update, frames=len(data_rows), interval=1000//FPS, blit=False)
plt.show()
