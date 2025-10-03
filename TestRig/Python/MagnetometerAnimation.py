import csv
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import matplotlib.animation as animation
from ahrs.filters import Madgwick

# ---------------------------
# Load CSV (only first 9 cols)
# ---------------------------
def load_sensor_data(filename):
    data = []
    with open(filename, 'r') as f:
        reader = csv.reader(f)
        for row in reader:
            if len(row) >= 9:  # only take first 9 values
                values = list(map(float, row[:9]))
                data.append(values)
    return np.array(data)

# ---------------------------
# Cube definition
# ---------------------------
def create_cube(size=1.0):
    # vertices of a cube
    r = size / 2.0
    vertices = np.array([
        [-r, -r, -r],
        [+r, -r, -r],
        [+r, +r, -r],
        [-r, +r, -r],
        [-r, -r, +r],
        [+r, -r, +r],
        [+r, +r, +r],
        [-r, +r, +r]
    ])
    faces = [
        [vertices[j] for j in [0,1,2,3]],
        [vertices[j] for j in [4,5,6,7]],
        [vertices[j] for j in [0,1,5,4]],
        [vertices[j] for j in [2,3,7,6]],
        [vertices[j] for j in [1,2,6,5]],
        [vertices[j] for j in [4,7,3,0]]
    ]
    return vertices, faces

# ---------------------------
# Rotation helper
# ---------------------------
def quat_to_rotmat(q):
    """Convert quaternion [w, x, y, z] to rotation matrix"""
    w, x, y, z = q
    R = np.array([
        [1-2*(y**2+z**2),   2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1-2*(x**2+z**2),   2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1-2*(x**2+y**2)]
    ])
    return R

# ---------------------------
# Main animation
# ---------------------------
def animate_cube(sensor_data):
    # Setup Madgwick filter
    madgwick = Madgwick()

    # Define cube
    vertices, faces = create_cube(1.0)

    # Setup matplotlib figure
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    ax.set_xlim([-1.5, 1.5])
    ax.set_ylim([-1.5, 1.5])
    ax.set_zlim([-1.5, 1.5])
    ax.set_box_aspect([1,1,1])

    poly = Poly3DCollection(faces, alpha=0.3, facecolor='cyan', edgecolor='k')
    ax.add_collection3d(poly)

    # Store quaternion
    q = np.array([1, 0, 0, 0])

    def update(frame):
        nonlocal q
        # Get current sensor values
        acc = sensor_data[frame, 0:3]
        gyr = sensor_data[frame, 3:6]
        mag = sensor_data[frame, 6:9]

        # Update orientation
        q = madgwick.updateMARG(q, gyr=gyr, acc=acc, mag=mag)

        # Apply rotation
        R = quat_to_rotmat(q)
        rotated_vertices = np.dot(vertices, R.T)

        new_faces = [
            [rotated_vertices[j] for j in [0,1,2,3]],
            [rotated_vertices[j] for j in [4,5,6,7]],
            [rotated_vertices[j] for j in [0,1,5,4]],
            [rotated_vertices[j] for j in [2,3,7,6]],
            [rotated_vertices[j] for j in [1,2,6,5]],
            [rotated_vertices[j] for j in [4,7,3,0]]
        ]
        poly.set_verts(new_faces)
        return poly,

    ani = animation.FuncAnimation(fig, update, frames=len(sensor_data), interval=30, blit=False)
    plt.show()

# ---------------------------
# Run script
# ---------------------------
if __name__ == "__main__":
    sensor_data = load_sensor_data("ble_record.csv")  # <-- put your CSV filename
    animate_cube(sensor_data)
