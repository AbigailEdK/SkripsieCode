import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation as R

def plot_quaternion(quat):
    """Visualize a quaternion as a rotated coordinate frame."""
    # Normalize
    splay = [ 0.343, -0.711, -0.36, -0.497] / np.linalg.norm([ 0.343, -0.711, -0.36, -0.497])
    splay_rot = R.from_quat(splay)

    quat = quat / np.linalg.norm(quat)
    rot = R.from_quat(quat)

    # Base coordinate frame
    origin = np.array([0, 0, 0])
    axes = splay_rot.apply(np.eye(3))  # Standard basis vectors

    # Rotated frame
    rotated_axes = rot.apply(axes)

    # Plot
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    colors = ['r', 'g', 'b']
    labels = ['X', 'Y', 'Z']

    for i in range(3):
        ax.quiver(*origin, *axes[i], color=colors[i], alpha=0.3, linewidth=2)
        ax.quiver(*origin, *rotated_axes[i], color=colors[i], linewidth=3)
        ax.text(*rotated_axes[i], labels[i], color=colors[i], fontsize=10)

    ax.set_xlim([-1, 1])
    ax.set_ylim([-1, 1])
    ax.set_zlim([-1, 1])
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title('Quaternion Orientation')
    plt.show()

# Example usage
if __name__ == "__main__":
    # Quaternion [x, y, z, w] — for example, 45° rotation about Z
    q = [0.085, 0.591, -0.784, -0.167]
    plot_quaternion(q)
