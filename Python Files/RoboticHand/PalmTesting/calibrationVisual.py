import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from scipy.spatial.transform import Rotation as R
import matplotlib.patches as patches

def quaternion_to_rotation_matrix(q):
    """Convert quaternion [w, x, y, z] to rotation matrix"""
    return R.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()

def plot_frame(ax, rotation_matrix, origin=[0, 0, 0], scale=1.0, label="", alpha=0.8):
    """Plot a coordinate frame (X=red, Y=green, Z=blue)"""
    colors = ['red', 'green', 'blue']
    labels = ['X', 'Y', 'Z']
    
    for i in range(3):
        end_point = origin + scale * rotation_matrix[:, i]
        ax.quiver(origin[0], origin[1], origin[2], 
                 rotation_matrix[0, i], rotation_matrix[1, i], rotation_matrix[2, i],
                 color=colors[i], alpha=alpha, arrow_length_ratio=0.1, linewidth=2)
        
        # Add axis labels at the end of each arrow
        ax.text(end_point[0], end_point[1], end_point[2], 
               f'{labels[i]}', color=colors[i], fontsize=8)
    
    # Add position label
    if label:
        ax.text(origin[0], origin[1], origin[2] + 0.2, label, 
               fontsize=10, ha='center', weight='bold')

def visualize_calibration_data():
    # Calibration data from your output
    # World frame quaternions [w, x, y, z]
    world_quats = {
        'Flat Palm': np.array([0.0972, 0.3081, -0.8761, -0.3577]),
        'Right Tilt': np.array([0.3552, -0.0009, -0.8986, 0.2577]),
        'Left Tilt': np.array([-0.3799, -0.6239, -0.3033, 0.6119]),
        'Upside Down': np.array([-0.7712, 0.6364, -0.014, -0.0078])
    }
    
    # Calibrated frame quaternions [w, x, y, z]
    cal_quats = {
        'Flat Palm': np.array([0.0972, 0.3081, -0.8761, -0.3577]),
        'Right Tilt': np.array([0.1256, 0.1448, 0.6568, 0.7293]),
        'Left Tilt': np.array([0.7165, -0.3277, 0.5882, -0.1823]),
        'Upside Down': np.array([-0.2766, -0.9023, -0.3013, 0.1362])
    }
    
    # Calibration angles
    angles = {
        'Right Tilt': np.array([75.78, 67.17, 74.19]),
        'Left Tilt': np.array([84.46, 14.78, -138.02]),
        'Upside Down': np.array([-174.43, -35.54, 35.15])
    }
    
    # Create figure with subplots
    fig = plt.figure(figsize=(20, 12))
    
    # 1. World Frame Orientations (3D)
    ax1 = fig.add_subplot(2, 4, 1, projection='3d')
    ax1.set_title('World Frame Orientations', fontsize=14, weight='bold')
    
    positions = [[0, 0, 0], [2, 0, 0], [0, 2, 0], [2, 2, 0]]
    colors = ['blue', 'red', 'green', 'orange']
    
    for i, (name, quat) in enumerate(world_quats.items()):
        rot_mat = quaternion_to_rotation_matrix(quat)
        plot_frame(ax1, rot_mat, positions[i], scale=0.8, label=name, alpha=0.7)
    
    ax1.set_xlim([-1, 3])
    ax1.set_ylim([-1, 3])
    ax1.set_zlim([-1, 2])
    ax1.set_xlabel('X')
    ax1.set_ylabel('Y')
    ax1.set_zlabel('Z')
    
    # 2. Calibrated Frame Orientations (3D)
    ax2 = fig.add_subplot(2, 4, 2, projection='3d')
    ax2.set_title('Calibrated Frame Orientations', fontsize=14, weight='bold')
    
    for i, (name, quat) in enumerate(cal_quats.items()):
        rot_mat = quaternion_to_rotation_matrix(quat)
        plot_frame(ax2, rot_mat, positions[i], scale=0.8, label=name, alpha=0.7)
    
    ax2.set_xlim([-1, 3])
    ax2.set_ylim([-1, 3])
    ax2.set_zlim([-1, 2])
    ax2.set_xlabel('X')
    ax2.set_ylabel('Y')
    ax2.set_zlabel('Z')
    
    # 3. Euler Angles Comparison (Bar Chart)
    ax3 = fig.add_subplot(2, 4, 3)
    ax3.set_title('Calibration Euler Angles', fontsize=14, weight='bold')
    
    positions_bar = np.arange(len(angles))
    width = 0.25
    
    roll_vals = [angles[name][0] for name in angles.keys()]
    pitch_vals = [angles[name][1] for name in angles.keys()]
    yaw_vals = [angles[name][2] for name in angles.keys()]
    
    ax3.bar(positions_bar - width, roll_vals, width, label='Roll', alpha=0.8, color='red')
    ax3.bar(positions_bar, pitch_vals, width, label='Pitch', alpha=0.8, color='green')
    ax3.bar(positions_bar + width, yaw_vals, width, label='Yaw', alpha=0.8, color='blue')
    
    ax3.set_xlabel('Calibration Position')
    ax3.set_ylabel('Angle (degrees)')
    ax3.set_xticks(positions_bar)
    ax3.set_xticklabels(['Right Tilt', 'Left Tilt', 'Upside Down'], rotation=45)
    ax3.legend()
    ax3.grid(True, alpha=0.3)
    
    # 4. Quaternion Components Comparison
    ax4 = fig.add_subplot(2, 4, 4)
    ax4.set_title('World Frame Quaternion Components', fontsize=14, weight='bold')
    
    names = list(world_quats.keys())
    x_pos = np.arange(len(names))
    
    w_vals = [world_quats[name][0] for name in names]
    x_vals = [world_quats[name][1] for name in names]
    y_vals = [world_quats[name][2] for name in names]
    z_vals = [world_quats[name][3] for name in names]
    
    width = 0.2
    ax4.bar(x_pos - 1.5*width, w_vals, width, label='w', alpha=0.8, color='purple')
    ax4.bar(x_pos - 0.5*width, x_vals, width, label='x', alpha=0.8, color='red')
    ax4.bar(x_pos + 0.5*width, y_vals, width, label='y', alpha=0.8, color='green')
    ax4.bar(x_pos + 1.5*width, z_vals, width, label='z', alpha=0.8, color='blue')
    
    ax4.set_xlabel('Calibration Position')
    ax4.set_ylabel('Quaternion Component Value')
    ax4.set_xticks(x_pos)
    ax4.set_xticklabels(names, rotation=45)
    ax4.legend()
    ax4.grid(True, alpha=0.3)
    
    # 5. Calibrated Frame Quaternion Components
    ax5 = fig.add_subplot(2, 4, 5)
    ax5.set_title('Calibrated Frame Quaternion Components', fontsize=14, weight='bold')
    
    w_vals_cal = [cal_quats[name][0] for name in names]
    x_vals_cal = [cal_quats[name][1] for name in names]
    y_vals_cal = [cal_quats[name][2] for name in names]
    z_vals_cal = [cal_quats[name][3] for name in names]
    
    ax5.bar(x_pos - 1.5*width, w_vals_cal, width, label='w', alpha=0.8, color='purple')
    ax5.bar(x_pos - 0.5*width, x_vals_cal, width, label='x', alpha=0.8, color='red')
    ax5.bar(x_pos + 0.5*width, y_vals_cal, width, label='y', alpha=0.8, color='green')
    ax5.bar(x_pos + 1.5*width, z_vals_cal, width, label='z', alpha=0.8, color='blue')
    
    ax5.set_xlabel('Calibration Position')
    ax5.set_ylabel('Quaternion Component Value')
    ax5.set_xticks(x_pos)
    ax5.set_xticklabels(names, rotation=45)
    ax5.legend()
    ax5.grid(True, alpha=0.3)
    
    # 6. Angular Differences Radar Chart
    ax6 = fig.add_subplot(2, 4, 6, projection='polar')
    ax6.set_title('Angular Differences from Flat Palm\n(Degrees)', fontsize=14, weight='bold', pad=20)
    
    # Calculate angular differences from flat palm
    flat_rot = R.from_quat([cal_quats['Flat Palm'][1], cal_quats['Flat Palm'][2], 
                           cal_quats['Flat Palm'][3], cal_quats['Flat Palm'][0]])
    
    theta = np.linspace(0, 2*np.pi, len(angles), endpoint=False)
    
    for i, (name, angle_set) in enumerate(angles.items()):
        # Use the magnitude of the angle vector as radius
        magnitude = np.linalg.norm(angle_set)
        ax6.plot(theta[i], magnitude, 'o', markersize=10, label=name)
        ax6.text(theta[i], magnitude + 10, name, ha='center', va='center')
    
    ax6.set_ylim(0, 200)
    ax6.grid(True)
    
    # 7. Quaternion Magnitude Check
    ax7 = fig.add_subplot(2, 4, 7)
    ax7.set_title('Quaternion Magnitudes (Should be ≈1)', fontsize=14, weight='bold')
    
    world_mags = [np.linalg.norm(quat) for quat in world_quats.values()]
    cal_mags = [np.linalg.norm(quat) for quat in cal_quats.values()]
    
    x_pos = np.arange(len(names))
    ax7.bar(x_pos - 0.2, world_mags, 0.4, label='World Frame', alpha=0.8, color='blue')
    ax7.bar(x_pos + 0.2, cal_mags, 0.4, label='Calibrated Frame', alpha=0.8, color='red')
    ax7.axhline(y=1.0, color='green', linestyle='--', label='Unit Quaternion')
    
    ax7.set_xlabel('Calibration Position')
    ax7.set_ylabel('Quaternion Magnitude')
    ax7.set_xticks(x_pos)
    ax7.set_xticklabels(names, rotation=45)
    ax7.legend()
    ax7.grid(True, alpha=0.3)
    
    # 8. Summary Statistics
    ax8 = fig.add_subplot(2, 4, 8)
    ax8.axis('off')
    ax8.set_title('Calibration Summary', fontsize=14, weight='bold')
    
    # Create summary text
    summary_text = """
CALIBRATION ANALYSIS:

Quaternion Magnitudes:
• World Frame: {:.3f} - {:.3f}
• Calibrated Frame: {:.3f} - {:.3f}

Max Angular Differences:
• Right Tilt: {:.1f}°
• Left Tilt: {:.1f}°  
• Upside Down: {:.1f}°

Calibration Quality:
• All quaternions normalized: {}
• Max deviation from unit: {:.4f}
    """.format(
        min(world_mags), max(world_mags),
        min(cal_mags), max(cal_mags),
        np.linalg.norm(angles['Right Tilt']),
        np.linalg.norm(angles['Left Tilt']),
        np.linalg.norm(angles['Upside Down']),
        "✓" if all(abs(m - 1.0) < 0.01 for m in world_mags + cal_mags) else "✗",
        max([abs(m - 1.0) for m in world_mags + cal_mags])
    )
    
    ax8.text(0.1, 0.9, summary_text, transform=ax8.transAxes, fontsize=10,
             verticalalignment='top', fontfamily='monospace',
             bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8))
    
    plt.tight_layout()
    plt.savefig('calibration_visualization.png', dpi=300, bbox_inches='tight')
    plt.show()

if __name__ == "__main__":
    visualize_calibration_data()