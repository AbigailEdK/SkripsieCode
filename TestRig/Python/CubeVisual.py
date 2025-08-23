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
madgwick = Madgwick(sampleperiod=1/100)  # match ESP32 rate
q = np.array([1.0, 0.0, 0.0, 0.0])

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

# Cube vertices (unit cube centered at origin)
vertices = np.array([[-0.5, -0.5, -0.5],
                     [0.5, -0.5, -0.5],
                     [0.5,  0.5, -0.5],
                     [-0.5,  0.5, -0.5],
                     [-0.5, -0.5,  0.5],
                     [0.5, -0.5,  0.5],
                     [0.5,  0.5,  0.5],
                     [-0.5,  0.5,  0.5]])

# Cube edges (pairs of vertices)
edges = [(0,1),(1,2),(2,3),(3,0),
         (4,5),(5,6),(6,7),(7,4),
         (0,4),(1,5),(2,6),(3,7)]

lines = [ax.plot([], [], [], 'b')[0] for _ in edges]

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
    # Receive UDP data
    sock.settimeout(0.01)
    try:
        data, _ = sock.recvfrom(1024)
        values = list(map(float, data.decode().strip().split(',')))
        if len(values) == 9:
            ax_, ay_, az_, gx, gy, gz, mx, my, mz = values
            # Convert gyro to rad/s if necessary
            q = madgwick.updateMARG(q, gyr=[gx, gy, gz], acc=[ax_, ay_, az_], mag=[mx, my, mz])
    except:
        pass  # no data

    R = quat_to_rotmat(q)
    rotated = vertices @ R.T  # rotate cube

    for i, (start, end) in enumerate(edges):
        lines[i].set_data([rotated[start,0], rotated[end,0]], [rotated[start,1], rotated[end,1]])
        lines[i].set_3d_properties([rotated[start,2], rotated[end,2]])
    return lines

ani = animation.FuncAnimation(fig, update, frames=200, interval=10, blit=False)
plt.show()
