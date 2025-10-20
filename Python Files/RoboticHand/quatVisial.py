import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation as R

def plot_quaternion(quat, orig_quat=None):
    """
    Visualize a quaternion as a rotated coordinate frame with rotation axis and arc.
    
    quat: target quaternion [x, y, z, w]
    orig_quat: optional original frame quaternion [x, y, z, w]
    """
    quat = np.array(quat) / np.linalg.norm(quat)
    rot = R.from_quat(quat)

    # Original frame
    if orig_quat is not None:
        orig_quat = np.array(orig_quat) / np.linalg.norm(orig_quat)
        orig_rot = R.from_quat(orig_quat)
        axes = orig_rot.apply(np.eye(3))
    else:
        axes = np.eye(3)

    # Rotated frame
    rotated_axes = rot.apply(axes)

    # Rotation vector: axis * angle
    rot_vec = rot.as_rotvec()
    angle = np.linalg.norm(rot_vec)
    angle_deg = np.degrees(angle)
    rot_axis = rot_vec / angle if angle > 1e-8 else np.array([0,0,0])

    # Plot
    origin = np.array([0,0,0])
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    colors = ['r', 'g', 'b']
    labels = ['X', 'Y', 'Z']

    # Original and rotated axes
    for i in range(3):
        ax.quiver(*origin, *axes[i], color=colors[i], alpha=0.3, linewidth=2)
        ax.quiver(*origin, *rotated_axes[i], color=colors[i], linewidth=3)
        ax.text(*rotated_axes[i], labels[i], color=colors[i], fontsize=10)

    # Rotation axis line through origin
    if np.linalg.norm(rot_axis) > 0:
        line_pts = np.array([rot_axis, -rot_axis])
        ax.plot(line_pts[:,0], line_pts[:,1], line_pts[:,2], color='m', linewidth=2)
        ax.text(*(rot_axis * 1.1), 'Axis', color='m', fontsize=10)

        # Small arc around axis (perpendicular plane)
        # Find a perpendicular vector
        perp = np.cross(rot_axis, [1,0,0])
        if np.linalg.norm(perp) < 1e-3:
            perp = np.cross(rot_axis, [0,1,0])
        perp = perp / np.linalg.norm(perp)

        # Generate arc points
        arc_radius = 0.3
        n_points = 50
        arc_pts = []
        for t in np.linspace(0, angle, n_points):
            pt = (perp * np.cos(t) +
                  np.cross(rot_axis, perp) * np.sin(t) +
                  rot_axis * np.dot(rot_axis, perp) * (1 - np.cos(t)))
            arc_pts.append(pt * arc_radius)
        arc_pts = np.array(arc_pts)
        ax.plot(arc_pts[:,0], arc_pts[:,1], arc_pts[:,2], color='k', linewidth=2)
        ax.text(*(arc_pts[-1]*1.05), f"{angle_deg:.1f}°", color='k', fontsize=10)

    ax.set_xlim([-1,1])
    ax.set_ylim([-1,1])
    ax.set_zlim([-1,1])
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title('Quaternion Orientation with Rotation Axis and Arc')
    plt.show()
# Example usage
if __name__ == "__main__":
    q =  [-0.227,  0.746, -0.194, -0.596]       # rotated quaternion
    orig = [-0.109, -0.161,  0.844, -0.5  ]     # original frame quaternion
    plot_quaternion(q, orig_quat=orig)
