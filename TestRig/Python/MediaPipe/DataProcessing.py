# from SerialFunctions import stream_serial
# from ahrs.filters import Madgwick
import numpy as np
import matplotlib.pyplot as plt
# from mpl_toolkits.mplot3d.art3d import Poly3DCollection
# import matplotlib.animation as animation
from scipy.spatial.transform import Rotation as R, Slerp
import pandas as pd
import os
from scipy.signal import savgol_filter


def load_quaternions(csv_file="palm_quaternions.csv"):
    """
    Loads palm quaternions from a CSV file.

    Returns:
        np.ndarray: Nx4 array of quaternions [w, x, y, z]
    """
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, csv_file)
    df = pd.read_csv(csv_path)
    return df.to_numpy()


import os
import pandas as pd
import numpy as np
from scipy.spatial.transform import Rotation as R

def compute_hand_quaternions(csv_file="hand_recording.csv", output_file="hand_quaternions.csv"):
    """
    Converts hand recording CSV (LM0, LM4, LM8, LM12, LM16, LM20) into a CSV of:
      - Palm quaternion (x,y,z,w)
      - Finger positions relative to wrist

    This version stabilizes the palm frame by using the average of all finger tips.

    Args:
        csv_file (str): Input CSV file in the same folder.
        output_file (str): CSV to save quaternions and relative positions.
    """
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, csv_file)
    df = pd.read_csv(csv_path)

    frames = []
    wrist_idx = 0
    fingertip_indices = [4, 8, 12, 16, 20]

    for i in range(len(df)):
        frame_data = {}
        wrist = df[[f"LM{wrist_idx}_x", f"LM{wrist_idx}_y", f"LM{wrist_idx}_z"]].iloc[i].to_numpy()

        # Compute palm z-axis as average of all finger tips relative to wrist
        finger_tips = [df[[f"LM{idx}_x", f"LM{idx}_y", f"LM{idx}_z"]].iloc[i].to_numpy() 
                       for idx in fingertip_indices]
        avg_tip = np.mean(finger_tips, axis=0)
        z_axis = avg_tip - wrist
        z_axis /= np.linalg.norm(z_axis)

        # Use index tip (LM8) to define approximate y-axis
        index_tip = df[["LM8_x","LM8_y","LM8_z"]].iloc[i].to_numpy()
        y_axis = index_tip - wrist
        y_axis -= np.dot(y_axis, z_axis) * z_axis  # orthogonalize
        y_axis /= np.linalg.norm(y_axis)

        x_axis = np.cross(y_axis, z_axis)
        x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)

        # Convert to quaternion
        R_mat = np.vstack([x_axis, y_axis, z_axis]).T
        frame_data["Palm"] = R.from_matrix(R_mat).as_quat()  # x, y, z, w

        # Fingers relative to wrist
        for idx, f_idx in enumerate(fingertip_indices):
            tip = df[[f"LM{f_idx}_x", f"LM{f_idx}_y", f"LM{f_idx}_z"]].iloc[i].to_numpy()
            frame_data[f"F{idx+1}"] = tip - wrist

        frames.append(frame_data)

    # Flatten data for CSV
    rows = []
    for f in frames:
        row = list(f["Palm"])
        for idx in range(len(fingertip_indices)):
            row.extend(f[f"F{idx+1}"])
        rows.append(row)

    # Column headers
    cols = ["Palm_x","Palm_y","Palm_z","Palm_w"]
    for idx in range(len(fingertip_indices)):
        cols.extend([f"F{idx+1}_x", f"F{idx+1}_y", f"F{idx+1}_z"])

    # Save CSV
    out_path = os.path.join(script_dir, output_file)
    pd.DataFrame(rows, columns=cols).to_csv(out_path, index=False)
    print(f"Saved hand quaternions to {out_path}")

def load_hand_quaternions(csv_file="hand_quaternions.csv"):
    """
    Returns dictionary with:
        'Palm' : Nx4 array of quaternions
        'Fingers': list of 5 Nx3 arrays of finger vectors relative to wrist
    """
    script_dir = os.path.dirname(os.path.abspath(__file__))
    df = pd.read_csv(os.path.join(script_dir, csv_file))

    palm = df[["Palm_x","Palm_y","Palm_z","Palm_w"]].to_numpy()
    fingers = [df[[f"F{i}_x", f"F{i}_y", f"F{i}_z"]].to_numpy() for i in range(1,6)]

    return {"Palm": palm, "Fingers": fingers}

def smooth_hand_data(hand_data, window_length=5, polyorder=2):
    """
    Smooths palm quaternions and finger vectors using Savitzky-Golay filter.

    Args:
        hand_data (dict): {'Palm': Nx4 quaternions, 'Fingers': list of 5 Nx3 arrays}
        window_length (int): smoothing window size (odd number)
        polyorder (int): polynomial order for Savitzky-Golay

    Returns:
        dict: smoothed hand data with same structure
    """
    # Smooth fingers
    fingers_smooth = []
    for finger in hand_data["Fingers"]:
        smoothed = np.zeros_like(finger)
        for i in range(3):  # x, y, z
            smoothed[:,i] = savgol_filter(finger[:,i], window_length, polyorder, mode='nearest')
        fingers_smooth.append(smoothed)

    # Smooth quaternions via spherical linear interpolation (SLERP)
    palm_quats = hand_data["Palm"]
    rotations = R.from_quat(palm_quats)
    euler = rotations.as_euler('xyz', degrees=False)
    euler_smooth = np.zeros_like(euler)
    for i in range(3):
        euler_smooth[:,i] = savgol_filter(euler[:,i], window_length, polyorder, mode='nearest')
    rotations_smooth = R.from_euler('xyz', euler_smooth)
    palm_quats_smooth = rotations_smooth.as_quat()

    return {"Palm": palm_quats_smooth, "Fingers": fingers_smooth}

def interpolate_hand_data(hand_data, factor=3):
    """
    Interpolates hand data to generate smoother motion between frames.

    Args:
        hand_data (dict): {'Palm': Nx4 quaternions, 'Fingers': list of 5 Nx3 arrays}
        factor (int): how many intermediate frames to generate between each original frame

    Returns:
        dict: interpolated hand data with same structure
    """
    N = len(hand_data["Palm"])
    
    # Interpolate Palm quaternions using Slerp
    palm_rot = R.from_quat(hand_data["Palm"])
    key_times = np.arange(N)
    slerp = Slerp(key_times, palm_rot)
    interp_times = np.linspace(0, N-1, (N-1)*factor + 1)
    palm_interp = slerp(interp_times).as_quat()

    # Interpolate finger positions linearly
    fingers_interp = []
    for finger in hand_data["Fingers"]:
        finger_interp = []
        for i in range(3):  # x, y, z
            interp_axis = np.interp(
                np.linspace(0, N-1, (N-1)*factor + 1),
                np.arange(N),
                finger[:,i]
            )
            finger_interp.append(interp_axis)
        fingers_interp.append(np.stack(finger_interp, axis=1))
    
    return {"Palm": palm_interp, "Fingers": fingers_interp}