from SerialFunctions import stream_serial
from ahrs.filters import Madgwick
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import matplotlib.animation as animation

# ----------------------------
# Madgwick setup
# ----------------------------
madgwick = Madgwick()
fs = 100.0  # IMU sampling rate (Hz)
q = np.array([1.0, 0.0, 0.0, 0.0])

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
# Quaternion → Rotation Matrix
# ----------------------------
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
R = quat_to_rotmat(q)
cube = cube_definition @ R.T
verts = [[cube[j] for j in face] for face in faces]
poly = Poly3DCollection(verts, facecolors=face_colors, edgecolor="k", alpha=0.8)
ax.add_collection3d(poly)

# ----------------------------
# Serial stream generator
# ----------------------------
def data_stream():
    global q
    for ax_, ay_, az_, gx_, gy_, gz_ in stream_serial():
        gyr = np.deg2rad([gx_, gy_, gz_])
        acc = np.array([ax_, ay_, az_], dtype=float)

        # Normalize accelerometer vector
        norm = np.linalg.norm(acc)
        if norm < 1e-6:
            print("⚠️ Skipped zero accelerometer sample")
            continue
        acc /= norm  # make it a unit vector

        # Madgwick update
        try:
            q_new = madgwick.updateIMU(q, gyr=gyr, acc=acc)
            if np.any(np.isnan(q_new)):
                print("⚠️ NaN detected in quaternion, skipping sample")
                continue
            q = q_new
            yield q
        except FloatingPointError:
            print("⚠️ Madgwick update failed, skipping sample")
            continue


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
