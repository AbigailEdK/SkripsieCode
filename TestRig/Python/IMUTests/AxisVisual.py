import socket
import numpy as np
from ahrs.filters import Madgwick
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib import animation

# ------------------- UDP Setup -------------------
UDP_IP = "0.0.0.0"  # listen on all interfaces
UDP_PORT = 1234
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))

# ------------------- Madgwick Filter -------------------
madgwick = Madgwick(sampleperiod=1/100)  # match ESP32 sending rate
q = np.array([1.0, 0.0, 0.0, 0.0])  # initial quaternion

# ------------------- Matplotlib 3D Setup -------------------
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_xlim([-1, 1])
ax.set_ylim([-1, 1])
ax.set_zlim([-1, 1])
ax.set_xlabel('X') 
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.view_init(elev=20, azim=30)

# Create lines for axes
lines = {
    'X': ax.plot([0,1],[0,0],[0,0],'r', linewidth=3)[0],
    'Y': ax.plot([0,0],[0,1],[0,0],'g', linewidth=3)[0],
    'Z': ax.plot([0,0],[0,0],[0,1],'b', linewidth=3)[0]
}

# ------------------- Quaternion to Rotation Matrix -------------------
def quat_to_rotmat(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y**2+z**2), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1-2*(x**2+z**2), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1-2*(x**2 + y**2)]
    ])

# ------------------- Animation Function -------------------
def update(frame):
    global q
    sock.settimeout(0.01)
    try:
        data, _ = sock.recvfrom(1024)
        values = list(map(float, data.decode().strip().split(',')))
        if len(values) == 9:
            ax_, ay_, az_, gx, gy, gz, mx, my, mz = values
            q = madgwick.updateMARG(q, gyr=[gx, gy, gz],
                                       acc=[ax_, ay_, az_],
                                       mag=[mx, my, mz])
    except:
        pass  # no data

    R = quat_to_rotmat(q)

    # Update axis lines
    origin = np.zeros(3)
    axes = np.eye(3)  # unit vectors along X, Y, Z
    rotated_axes = axes @ R.T

    lines['X'].set_data([0, rotated_axes[0,0]], [0, rotated_axes[0,1]])
    lines['X'].set_3d_properties([0, rotated_axes[0,2]])

    lines['Y'].set_data([0, rotated_axes[1,0]], [0, rotated_axes[1,1]])
    lines['Y'].set_3d_properties([0, rotated_axes[1,2]])

    lines['Z'].set_data([0, rotated_axes[2,0]], [0, rotated_axes[2,1]])
    lines['Z'].set_3d_properties([0, rotated_axes[2,2]])

    return lines.values()

ani = animation.FuncAnimation(fig, update, interval=10)
plt.show()
