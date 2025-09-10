import numpy as np
from ahrs.filters import Madgwick
import numpy as np
from vpython import vector, cylinder, sphere, rate, scene
import numpy as np
from scipy.spatial.transform import Rotation as R

# -----------------------------
# Wrapper for each IMU
# -----------------------------
class MadgwickFilterWrapper:
    def __init__(self, beta=0.1, sample_period=1/100):
        """
        beta: Madgwick gain
        sample_period: seconds between samples
        """
        self.filter = Madgwick(beta=beta, sampleperiod=sample_period)
        self.quaternion = np.array([1, 0, 0, 0])  # initial orientation

    def update(self, acc, gyro, mag=None):
        """
        acc: np.array([ax, ay, az])
        gyro: np.array([gx, gy, gz])
        mag: np.array([mx, my, mz]) (optional)
        """
        if mag is not None:
            self.quaternion = self.filter.updateMARG(self.quaternion, acc, gyro, mag)
        else:
            self.quaternion = self.filter.updateIMU(self.quaternion, acc, gyro)
        return self.quaternion

# -----------------------------
# Parse serial data
# -----------------------------
def parse_serial_data(line):
    """
    Parse a serial line like:
    [palm coords][LSM1 coords][LSM2 coords][...][LSM5 coords]
    Returns: dict with keys 'palm', 'fingers' (list of 5)
    """
    values = [float(x) for x in line.strip().split(',')]
    
    palm = np.array(values[0:9])        # ax, ay, az, gx, gy, gz, mx, my, mz
    fingers = []
    for i in range(5):
        start = 9 + i*6                 # each finger has 6 values: ax, ay, az, gx, gy, gz
        fingers.append(np.array(values[start:start+6]))
    
    return {'palm': palm, 'fingers': fingers}

# -----------------------------
# Compute relative quaternion
# -----------------------------
def compute_relative_quaternion(palm_quat, finger_quat):
    """
    q_relative = q_palm^-1 * q_finger
    """
    q_inv = np.array([palm_quat[0], -palm_quat[1], -palm_quat[2], -palm_quat[3]])
    return quat_multiply(q_inv, finger_quat)

def quat_multiply(q1, q2):
    """
    Hamilton product: q = q1 * q2
    """
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    w = w1*w2 - x1*x2 - y1*y2 - z1*z2
    x = w1*x2 + x1*w2 + y1*z2 - z1*y2
    y = w1*y2 - x1*z2 + y1*w2 + z1*x2
    z = w1*z2 + x1*y2 - y1*x2 + z1*w2
    return np.array([w, x, y, z])

# -----------------------------
# Update all filters
# -----------------------------
def update_all_filters(palm_wrapper, finger_wrappers, data_dict):
    """
    palm_wrapper: MadgwickFilterWrapper for the palm
    finger_wrappers: list of 5 MadgwickFilterWrapper for fingers
    data_dict: output from parse_serial_data
    Returns: dict with keys 'palm', 'fingers' (list of relative quaternions)
    """
    palm_data = data_dict['palm']
    palm_acc = palm_data[0:3]
    palm_gyro = palm_data[3:6]
    palm_mag = palm_data[6:9]

    # Update palm filter (with mag)
    palm_quat = palm_wrapper.update(palm_acc, palm_gyro, palm_mag)

    # Update finger filters (no mag)
    finger_quats = []
    for i, fw in enumerate(finger_wrappers):
        finger_data = data_dict['fingers'][i]
        finger_acc = finger_data[0:3]
        finger_gyro = finger_data[3:6]
        fq = fw.update(finger_acc, finger_gyro)
        finger_quats.append(compute_relative_quaternion(palm_quat, fq))

    return {'palm': palm_quat, 'fingers': finger_quats}

# -----------------------------
# Convert a quaternion to Euler angles
# -----------------------------
def quat_to_euler(q):
    """
    Convert quaternion to Euler angles (roll, pitch, yaw) in radians.
    q: np.array([w, x, y, z])
    Returns: np.array([roll, pitch, yaw])
    """
    r = R.from_quat([q[1], q[2], q[3], q[0]])  # scipy expects [x, y, z, w]
    return r.as_euler('xyz', degrees=False)

# -----------------------------
# Map relative quaternion to finger joint angles
# -----------------------------
def finger_quat_to_joint_angles(finger_quat):
    """
    finger_quat: quaternion relative to palm
    Returns: dict with joint angles in radians: {'MCP', 'PIP', 'DIP'}
    """
    # Convert to Euler angles
    roll, pitch, yaw = quat_to_euler(finger_quat)

    # For simplicity:
    # MCP -> pitch (flexion/extension at knuckle)
    # PIP -> roll (first finger joint)
    # DIP -> yaw (tip joint rotation)
    # You can change the mapping depending on your finger model
    return {
        'MCP': pitch,
        'PIP': roll,
        'DIP': yaw
    }

def finger_vector_to_joint_angles(finger_vectors, wrist_vector=np.array([0,0,1])):
    """
    Converts finger vectors (tip relative to wrist) into MCP/PIP/DIP joint angles.
    This is a simplified approximation assuming bending along one axis.

    Args:
        finger_vectors: Nx3 array of finger tip vectors
        wrist_vector: reference vector for neutral pose

    Returns:
        Nx3 array of joint angles [MCP, PIP, DIP] in radians
    """
    N = len(finger_vectors)
    angles = np.zeros((N,3))
    # Simple method: project onto plane and compute angles relative to wrist_vector
    for i in range(N):
        vec = finger_vectors[i]
        # MCP as angle between projection onto yz-plane and wrist
        proj_yz = np.array([0, vec[1], vec[2]])
        proj_yz /= np.linalg.norm(proj_yz)
        mcp_angle = np.arccos(np.clip(np.dot(proj_yz, wrist_vector), -1.0, 1.0))
        # For simplicity, PIP and DIP as fractions of MCP
        pip_angle = 0.6 * mcp_angle
        dip_angle = 0.4 * mcp_angle
        angles[i] = [mcp_angle, pip_angle, dip_angle]
    return angles

def hand_data_to_joint_angles(hand_data):
    """
    Converts full hand data (Palm quaternions + Finger vectors) to:
        - palm_quats: Nx4 array
        - finger_joints: list of 5 Nx3 arrays (MCP,PIP,DIP)

    Returns:
        dict: {'Palm': Nx4, 'Fingers': list of 5 Nx3 arrays}
    """
    palm_quats = hand_data["Palm"]
    finger_joints = [finger_vector_to_joint_angles(fv) for fv in hand_data["Fingers"]]
    return {"Palm": palm_quats, "Fingers": finger_joints}

def prepare_hand_for_visualization(hand_data, smooth=True, interpolate=True, window=5, factor=3):
    """
    Prepares hand data for smooth real-time playback.
    """
    if smooth:
        hand_data = smooth_hand_data(hand_data, window_length=window, polyorder=2)
    if interpolate:
        hand_data = interpolate_hand_data(hand_data, factor=factor)
    return hand_data


# -----------------------------
# Convert all fingers to joint angles
# -----------------------------
def all_fingers_to_joint_angles(finger_quats):
    """
    finger_quats: list of 5 relative quaternions
    Returns: list of dicts for each finger
    """
    return [finger_quat_to_joint_angles(fq) for fq in finger_quats]

# -----------------------------
# Example: Integrating with previous Madgwick pipeline
# -----------------------------
def update_hand_joints(palm_filter, finger_filters, data_dict):
    """
    Returns dict with:
        'palm_quat': np.array([w, x, y, z])
        'finger_joints': list of 5 dicts with joint angles
    """
    quats = update_all_filters(palm_filter, finger_filters, data_dict)
    finger_joints = all_fingers_to_joint_angles(quats['fingers'])
    return {
        'palm_quat': quats['palm'],
        'finger_joints': finger_joints
    }

# -----------------------------
# Finger model
# -----------------------------
class Finger:
    def __init__(self, base_pos, lengths=[0.04, 0.03, 0.02], color=(0.8,0.5,0.3)):
        self.base_pos = np.array(base_pos)
        self.joints = [self.base_pos]
        self.bones = []
        self.lengths = lengths
        self.color = color
        # Create bones
        for i in range(3):
            start = vector(*self.joints[-1])
            end = start + vector(0, lengths[i], 0)
            bone = cylinder(pos=start, axis=end-start, radius=0.005, color=vector(*color))
            self.bones.append(bone)
            self.joints.append(np.array([end.x, end.y, end.z]))

    def update(self, angles, palm_rot_matrix):
        """
        angles: dict with 'MCP', 'PIP', 'DIP' in radians
        palm_rot_matrix: 3x3 numpy array to rotate finger with the palm
        """
        x, y, z = self.base_pos
        # Apply palm rotation to base position
        base_rotated = palm_rot_matrix @ self.base_pos
        x, y, z = base_rotated

        # Sequentially compute bone endpoints
        a1, a2, a3 = angles['MCP'], angles['PIP'], angles['DIP']

        # Bone 1
        end1_local = np.array([0, self.lengths[0]*np.cos(a1), self.lengths[0]*np.sin(a1)])
        end1 = palm_rot_matrix @ end1_local + base_rotated
        self.bones[0].pos = vector(*base_rotated)
        self.bones[0].axis = vector(*(end1 - base_rotated))

        # Bone 2
        end2_local = np.array([0, self.lengths[1]*np.cos(a2), self.lengths[1]*np.sin(a2)])
        end2 = palm_rot_matrix @ end2_local + end1
        self.bones[1].pos = vector(*end1)
        self.bones[1].axis = vector(*(end2 - end1))

        # Bone 3
        end3_local = np.array([0, self.lengths[2]*np.cos(a3), self.lengths[2]*np.sin(a3)])
        end3 = palm_rot_matrix @ end3_local + end2
        self.bones[2].pos = vector(*end2)
        self.bones[2].axis = vector(*(end3 - end2))

# -----------------------------
# Hand model
# -----------------------------
class Hand3D:
    def __init__(self):
        # Palm as a box
        self.palm = box(pos=vector(0,0,0), size=vector(0.1, 0.02, 0.06), color=vector(0.7,0.5,0.3))
        # Base positions for fingers relative to palm center
        self.finger_bases = [
            [-0.03, 0.01, 0],  # Thumb
            [-0.01, 0.01, 0],  # Index
            [0.01, 0.01, 0],   # Middle
            [0.03, 0.01, 0],   # Ring
            [0.05, 0.01, 0]    # Pinky
        ]
        self.fingers = [Finger(base) for base in self.finger_bases]

    def update(self, finger_joints, palm_quat):
        """
        finger_joints: list of 5 dicts with MCP/PIP/DIP angles
        palm_quat: np.array([w, x, y, z])
        """
        # Convert quaternion to rotation matrix
        r = R.from_quat([palm_quat[1], palm_quat[2], palm_quat[3], palm_quat[0]])
        rot_matrix = r.as_matrix()
        # Update palm orientation
        self.palm.axis = vector(*rot_matrix[:,0])
        self.palm.up = vector(*rot_matrix[:,1])
        # Update fingers with palm rotation
        for i, fj in enumerate(finger_joints):
            self.fingers[i].update(fj, rot_matrix)

# -----------------------------
# Example real-time loop
# -----------------------------
def run_simulation(palm_filter, finger_filters, ser):
    hand = Hand3D()
    scene.center = vector(0, 0.05, 0)
    scene.autoscale = True

    while True:
        rate(60)
        line = ser.readline().decode('utf-8')
        data = parse_serial_data(line)
        hand_data = update_hand_joints(palm_filter, finger_filters, data)
        hand.update(hand_data['finger_joints'], hand_data['palm_quat'])

# -----------------------------
# Hand calibration
# -----------------------------
def calibrate_hand(palm_filter, finger_filters, ser, num_samples=100):
    """
    Reads the glove in a neutral flat-hand pose and returns calibration offsets.
    
    Returns:
        dict with:
            'palm_quat_offset': np.array([w,x,y,z])
            'finger_quat_offsets': list of 5 quaternions
    """
    print("Place your hand in a neutral flat pose. Calibrating...")
    
    palm_quats = []
    finger_quats = [[] for _ in range(5)]

    for _ in range(num_samples):
        line = ser.readline().decode('utf-8')
        data = parse_serial_data(line)
        quats = update_all_filters(palm_filter, finger_filters, data)
        
        palm_quats.append(quats['palm'])
        for i, fq in enumerate(quats['fingers']):
            finger_quats[i].append(fq)
    
    # Average quaternions
    def average_quaternion(q_list):
        q_mat = np.stack(q_list)
        # Simple average, then normalize
        q_avg = np.mean(q_mat, axis=0)
        return q_avg / np.linalg.norm(q_avg)
    
    palm_quat_offset = average_quaternion(palm_quats)
    finger_quat_offsets = [average_quaternion(fqs) for fqs in finger_quats]

    print("Calibration complete.")
    return {
        'palm_quat_offset': palm_quat_offset,
        'finger_quat_offsets': finger_quat_offsets
    }

# -----------------------------
# Apply calibration to quaternions
# -----------------------------
def apply_calibration(palm_quat, finger_quats, calibration):
    """
    Adjusts quaternions based on calibration offsets.
    
    Returns:
        palm_quat_corrected, finger_quats_corrected (list)
    """
    # Compute relative to initial neutral pose
    q_inv_palm = np.array([calibration['palm_quat_offset'][0],
                           -calibration['palm_quat_offset'][1],
                           -calibration['palm_quat_offset'][2],
                           -calibration['palm_quat_offset'][3]])
    palm_corrected = quat_multiply(q_inv_palm, palm_quat)
    
    fingers_corrected = []
    for i, fq in enumerate(finger_quats):
        q_inv_finger = np.array([calibration['finger_quat_offsets'][i][0],
                                 -calibration['finger_quat_offsets'][i][1],
                                 -calibration['finger_quat_offsets'][i][2],
                                 -calibration['finger_quat_offsets'][i][3]])
        fq_corrected = quat_multiply(q_inv_finger, fq)
        # Then compute relative to corrected palm
        fq_relative = compute_relative_quaternion(palm_corrected, fq_corrected)
        fingers_corrected.append(fq_relative)

    return palm_corrected, fingers_corrected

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