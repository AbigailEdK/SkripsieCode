from SerialFunctions import stream_serial  # your existing function
from ahrs.filters import Madgwick
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import matplotlib.animation as animation

# ----------------------------
# Madgwick setup
# ----------------------------
madgwick = Madgwick()
fs = 100.0
q_anchor = np.array([1.0, 0.0, 0.0, 0.0])
q_secondary = np.array([1.0, 0.0, 0.0, 0.0])

# ----------------------------
# Cube definition
# ----------------------------
cube_definition = np.array([
    [-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],
    [-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]
])
faces = [[0,1,2,3],[4,5,6,7],[0,1,5,4],[2,3,7,6],[1,2,6,5],[4,7,3,0]]
face_colors_anchor = ["lightblue"]*6
face_colors_secondary = ["lightgreen"]*6

# ----------------------------
# Quaternion helpers
# ----------------------------
def quat_to_rotmat(q):
    w,x,y,z = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1-2*(x*x+z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1-2*(x*x+y*y)]
    ])

def quat_conjugate(q):
    w,x,y,z = q
    return np.array([w,-x,-y,-z])

def quat_multiply(q1,q2):
    w1,x1,y1,z1 = q1
    w2,x2,y2,z2 = q2
    w = w1*w2 - x1*x2 - y1*y2 - z1*z2
    x = w1*x2 + x1*w2 + y1*z2 - z1*y2
    y = w1*y2 - x1*z2 + y1*w2 + z1*x2
    z = w1*z2 + x1*y2 - y1*x2 + z1*w2
    return np.array([w,x,y,z])

# ----------------------------
# Visualization setup
# ----------------------------
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_xlim([-3,3]); ax.set_ylim([-3,3]); ax.set_zlim([-3,3])
ax.set_box_aspect([1,1,1])

cube_anchor = cube_definition.copy()
cube_secondary = cube_definition.copy()
verts_anchor = [[cube_anchor[j] for j in face] for face in faces]
verts_secondary = [[cube_secondary[j] for j in face] for face in faces]

poly_anchor = Poly3DCollection(verts_anchor, facecolors=face_colors_anchor, edgecolor='k', alpha=0.8)
poly_secondary = Poly3DCollection(verts_secondary, facecolors=face_colors_secondary, edgecolor='k', alpha=0.8)
ax.add_collection3d(poly_anchor)
ax.add_collection3d(poly_secondary)

# ----------------------------
# Data stream generator
# ----------------------------
def normalize_acc(acc):
    norm = np.linalg.norm(acc)
    if norm < 1e-6: return None
    return acc / norm

def data_stream():
    global q_anchor, q_secondary
    gen = stream_serial()
    # Take first sample as anchor reference
    ax_,ay_,az_,gx_,gy_,gz_ = next(gen)
    acc = normalize_acc(np.array([ax_,ay_,az_]))
    gyr = np.deg2rad([gx_,gy_,gz_])
    q_anchor_ref = madgwick.updateIMU(q_anchor, gyr=gyr, acc=acc)

    while True:
        # Read next sample
        ax_,ay_,az_,gx_,gy_,gz_ = next(gen)
        acc = normalize_acc(np.array([ax_,ay_,az_]))
        gyr = np.deg2rad([gx_,gy_,gz_])
        if acc is None: continue

        # Update anchor (optional: keep anchor static)
        q_anchor = q_anchor_ref

        # Update secondary
        q_secondary = madgwick.updateIMU(q_secondary, gyr=gyr, acc=acc)

        # Relative orientation
        q_rel = quat_multiply(quat_conjugate(q_anchor_ref), q_secondary)
        yield q_anchor, q_rel

# ----------------------------
# Animation update
# ----------------------------
def update(data):
    q_anchor, q_rel = data
    cube_anchor_rot = cube_definition @ quat_to_rotmat(q_anchor).T
    cube_secondary_rot = cube_definition @ quat_to_rotmat(q_rel).T
    poly_anchor.set_verts([[cube_anchor_rot[j] for j in face] for face in faces])
    poly_secondary.set_verts([[cube_secondary_rot[j] for j in face] for face in faces])
    return poly_anchor, poly_secondary

# ----------------------------
# Animate
# ----------------------------
ani = animation.FuncAnimation(fig, update, frames=data_stream, interval=1000/fs, blit=False, cache_frame_data=False)
print("Starting dual-cube visualization...")
plt.show()
