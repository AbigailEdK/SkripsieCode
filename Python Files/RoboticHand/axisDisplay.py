import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def plot_axis(axis_vec):
    # Normalize the input vector
    axis_vec = np.array(axis_vec, dtype=float)
    axis_vec /= np.linalg.norm(axis_vec)

    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')

    # Base coordinate frame (X=red, Y=green, Z=blue)
    origin = np.zeros(3)
    ax.quiver(*origin, 1, 0, 0, color='r', label='X-axis', length=1)
    ax.quiver(*origin, 0, 1, 0, color='g', label='Y-axis', length=1)
    ax.quiver(*origin, 0, 0, 1, color='b', label='Z-axis', length=1)

    # New rotation axis (yellow)
    ax.quiver(*origin, *axis_vec, color='y', linewidth=3, label='Rotation Axis')

    # Visual settings
    ax.set_xlim([-1, 1])
    ax.set_ylim([-1, 1])
    ax.set_zlim([-1, 1])
    ax.set_box_aspect([1,1,1])
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.legend()
    plt.title(f"Rotation Axis: {np.round(axis_vec, 3)}")
    plt.show()

# Example usage
plot_axis([-0.30415879, -0.74157512, -0.59795801])
