from SerialFunctions import stream_serial
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import matplotlib.animation as animation

# ----------------------------
# Sampling rate and filter setup
# ----------------------------
fs = 100.0  # Hz
dt = 1.0/fs
alpha = 0.98   # complementary filter weight

# ----------------------------
# Cube definition
# ----------------------------
cube_definition = np.array([
    [-1, -1, -1],
    [+1, -1, -1],
    [+1, +1, -1],
    [-1, +1, -1],
    [-1, -1, +1],
    [+1, -1, +1],
    [+1, +1, +1],
    [-1, +1, +1]
])

faces = [
    [0,1,2,3],  # bottom
    [4,5,6,7],  # top
    [0,1,5,4],  # front
    [2,3,7,6],  # back
    [1,2,6,5],  # right
    [4,7,3,0]   # left
]

face_colors = ["blue", "red", "lightgray", "lightgray", "lightgray", "lightgray"]

# ----------------------------
# Quaternion helpers
# ----------------------------
def euler_to_quat(roll, pitch, yaw):
    cr = np.cos(roll/2); sr = np.sin(roll/2)
    cp = np.cos(pitch/2); sp = np.sin(pitch/2)
    cy = np.cos(yaw/2); sy = np.sin(yaw/2)

    w = cr*cp*cy + sr*sp*sy
    x = sr*cp*cy - cr*sp*sy
    y = cr*sp*cy + sr*cp*sy
    z = cr*cp*sy - sr*sp*cy
    return np.array([w,x,y,z])

def quat_to_rotmat(q):
    w, x, y, z = q
    return np.array([
        [1-2*(y*y+z*z),   2*(x*y - z*w),   2*(x*z + y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z),   2*(y*z - x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]
    ])

# ----------------------------
# Visualization setup
# ----------------------------
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_xlim([-2,2])
ax.set_ylim([-2,2])
ax.set_zlim([-2,2])
ax.set_box_aspect([1,1,1])

# Initial cube
roll = pitch = yaw = 0.0
q = euler_to_quat(roll, pitch, yaw)
R = quat_to_rotmat(q)
cube = cube_definition @ R.T
verts = [[cube[j] for j in face] for face in faces]
poly = Poly3DCollection(verts, facecolors=face_colors, edgecolor="k", alpha=0.8)
ax.add_collection3d(poly)

# ----------------------------
# Serial stream generator
# ----------------------------
def data_stream():
    global roll, pitch, yaw
    for ax_, ay_, az_, gx_, gy_, gz_ in stream_serial():
        # Gyro integration (convert to rad/s)
        gx, gy, gz = np.deg2rad([gx_, gy_, gz_])
        roll += gx * dt
        pitch += gy * dt
        yaw += gz * dt   # will drift

        # Accelerometer angle (roll/pitch from gravity)
        norm = np.linalg.norm([ax_, ay_, az_])
        if norm > 1e-6:
            axn, ayn, azn = ax_/norm, ay_/norm, az_/norm
            acc_roll = np.arctan2(ayn, azn)
            acc_pitch = np.arctan2(-axn, np.sqrt(ayn*ayn + azn*azn))

            # Complementary filter
            roll  = alpha * roll  + (1-alpha) * acc_roll
            pitch = alpha * pitch + (1-alpha) * acc_pitch

        # Convert to quaternion
        q = euler_to_quat(roll, pitch, yaw)
        yield q

# ----------------------------
# Animation update
# ----------------------------
def update(q):
    R = quat_to_rotmat(q)
    cube = cube_definition @ R.T
    verts = [[cube[j] for j in face] for face in faces]
    poly.set_verts(verts)
    poly.set_facecolor(face_colors)
    return poly,

ani = animation.FuncAnimation(
    fig, update, frames=data_stream,
    interval=1000/fs, blit=False, cache_frame_data=False
)

print("Starting visualization... Press Ctrl+C to exit.")
plt.show()
