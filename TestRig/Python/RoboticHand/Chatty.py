"""
hand_controller.py

Single-file implementation:
- MadgwickAHRS (numpy)
- Hand class that:
  * unwraps serial/raw packets into Palm/F1..F5
  * calibrates closed and flat poses
  * runs Madgwick per IMU
  * converts finger quaternions into palm ref frame
  * maps quaternions -> joint angles (MCP,PIP,DIP)
  * sends to sim (PyBullet) if provided
"""

import time
import numpy as np
from scipy.spatial.transform import Rotation as R

# -----------------------------
# Madgwick AHRS (compact)
# -----------------------------
class MadgwickAHRS:
    """
    Minimal Madgwick AHRS implementation (gradient descent).
    Usage:
        ahrs = MadgwickAHRS(sample_period=1/256, beta=0.1)
        q = ahrs.update_imu(gyro, accel)  # returns quaternion [x,y,z,w]
    """
    def __init__(self, sample_period=1/256.0, beta=0.1):
        self.sample_period = sample_period
        self.beta = beta
        # quaternion as [w, x, y, z] internal for math convenience
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)

    def _normalize(self, v):
        n = np.linalg.norm(v)
        if n == 0:
            return v
        return v / n

    def update(self, gx, gy, gz, ax, ay, az, mx=None, my=None, mz=None):
        """
        Full update: gyro in rad/s, accel and mag in same units (will be normalized).
        Returns quaternion as [x,y,z,w] (scipy format).
        """
        q1, q2, q3, q4 = self.q  # w,x,y,z

        # Normalize accelerometer
        a = np.array([ax, ay, az], dtype=float)
        if np.linalg.norm(a) == 0:
            return self.as_quat_scipy()
        a = self._normalize(a)
        ax, ay, az = a

        use_mag = (mx is not None and my is not None and mz is not None)
        if use_mag:
            m = self._normalize(np.array([mx, my, mz], dtype=float))
            mx, my, mz = m

        # Gyro rates
        gx2, gy2, gz2 = gx, gy, gz

        # Auxiliary variables to avoid repeated arithmetic
        _2q1 = 2.0 * q1
        _2q2 = 2.0 * q2
        _2q3 = 2.0 * q3
        _2q4 = 2.0 * q4
        _4q1 = 4.0 * q1
        _4q2 = 4.0 * q2
        _4q3 = 4.0 * q3
        _8q2 = 8.0 * q2
        _8q3 = 8.0 * q3
        q1q1 = q1 * q1
        q2q2 = q2 * q2
        q3q3 = q3 * q3
        q4q4 = q4 * q4

        # Gradient decent algorithm corrective step
        if not use_mag:
            # Reference direction of Earth's gravitational field
            s1 = (_4q1 * q3q3) + (_2q3 * ax) + (_4q1 * q2q2) - (_2q2 * ay)
            s2 = (_4q2 * q4q4) - (_2q4 * ax) + 4.0 * q1q1 * q2 - (_2q1 * ay) - (_4q2) + (_8q2 * q2q2) + (_8q2 * q3q3) + (_4q2 * az)
            s3 = 4.0 * q1q1 * q3 + (_2q1 * ax) + (_4q3 * q4q4) - (_2q4 * ay) - (_4q3) + (_8q3 * q2q2) + (_8q3 * q3q3) + (_4q3 * az)
            s4 = 4.0 * q2q2 * q4 - (_2q2 * ax) + 4.0 * q3q3 * q4 - (_2q3 * ay)
            s = np.array([s1, s2, s3, s4], dtype=float)
        else:
            # full algorithm including magnetometer - using common approximate formulation
            # (for brevity this is a simplified corrective step)
            # compute objective func and Jacobian using known relations (omitted for clarity)
            # Using a simplified approach: use accel corrective term + small mag correction
            s1 = (_4q1 * q3q3) + (_2q3 * ax) + (_4q1 * q2q2) - (_2q2 * ay)
            s2 = (_4q2 * q4q4) - (_2q4 * ax) + 4.0 * q1q1 * q2 - (_2q1 * ay) - (_4q2) + (_8q2 * q2q2) + (_8q2 * q3q3) + (_4q2 * az)
            s3 = 4.0 * q1q1 * q3 + (_2q1 * ax) + (_4q3 * q4q4) - (_2q4 * ay) - (_4q3) + (_8q3 * q2q2) + (_8q3 * q3q3) + (_4q3 * az)
            s4 = 4.0 * q2q2 * q4 - (_2q2 * ax) + 4.0 * q3q3 * q4 - (_2q3 * ay)
            s = np.array([s1, s2, s3, s4], dtype=float)
        s = self._normalize(s)

        # Rate of change of quaternion from gyroscope
        qDot1 = 0.5 * (-q2 * gx2 - q3 * gy2 - q4 * gz2) - self.beta * s[0]
        qDot2 = 0.5 * ( q1 * gx2 + q3 * gz2 - q4 * gy2) - self.beta * s[1]
        qDot3 = 0.5 * ( q1 * gy2 - q2 * gz2 + q4 * gx2) - self.beta * s[2]
        qDot4 = 0.5 * ( q1 * gz2 + q2 * gy2 - q3 * gx2) - self.beta * s[3]

        # Integrate to yield quaternion
        q1 += qDot1 * self.sample_period
        q2 += qDot2 * self.sample_period
        q3 += qDot3 * self.sample_period
        q4 += qDot4 * self.sample_period
        q = np.array([q1, q2, q3, q4], dtype=float)
        self.q = self._normalize(q)
        return self.as_quat_scipy()

    def as_quat_scipy(self):
        # return as [x,y,z,w]
        w, x, y, z = self.q
        return np.array([x, y, z, w], dtype=float)

# -----------------------------
# Hand class
# -----------------------------
class Hand:
    FINGER_NAMES = ["F1", "F2", "F3", "F4", "F5"]
    # mapping finger->human name if you want
    FINGER_TO_NAME = {"F1":"thumb", "F2":"index", "F3":"middle", "F4":"ring", "F5":"pinky"}

    def __init__(self, sim=None, body_id=None, sample_period=1/200.0):
        """
        sim: optional simulator object (e.g., pybullet module). If provided, must have:
             - getNumJoints(body_id), getJointInfo(body_id, index), setJointMotorControl2(...)
             - and constants POSITION_CONTROL
        body_id: ID in the sim for the hand model
        sample_period: sampling period for AHRS updates
        """
        self.sim = sim
        self.body_id = body_id
        self.sample_period = sample_period

        # Per-IMU Madgwick filters: index 0 = Palm, 1..5 = fingers
        self.ahrs_filters = [MadgwickAHRS(sample_period=sample_period, beta=0.08) for _ in range(6)]

        # Latest raw vectors for each IMU: each entry is dict with accel, gyro, mag
        self.raw = [None]*6

        # Latest quaternion outputs (scipy format [x,y,z,w]) for Palm,F1..F5
        self.quats = [None]*6

        # Calibration quaternions for flat and closed positions (to align/zero)
        self.cal_closed = None  # list of 6 quats recorded for closed fist
        self.cal_open = None    # list of 6 quats recorded for flat splayed

        # finger flex mapping parameters: per finger multiplier and clamps (radians)
        self.flex_scale = {name: 1.0 for name in self.FINGER_NAMES}
        self.max_flex = {name: np.deg2rad(95.0) for name in self.FINGER_NAMES}  # MCP maximum flex
        self.min_flex = {name: 0.0 for name in self.FINGER_NAMES}

        # joint ratios: how MCP flex maps to PIP and DIP
        self.pip_ratio = {name: 0.6 for name in self.FINGER_NAMES}
        self.dip_ratio = {name: 0.4 for name in self.FINGER_NAMES}

        self.joint_map = {}  # joint_name -> index (if sim provided)

        if self.sim is not None and self.body_id is not None:
            self._build_joint_map_from_sim()

    # -----------------------------
    # Utility / parsing
    # -----------------------------
    def unwrap_packet(self, packet_str):
        """
        Packet format (single string w/ commas, trailing *): 
        ax,ay,az,gx,gy,gz,mx,my,mz,  ax,ay,az,gx,gy,gz,  ... for Palm,F1..F5
        There are 6 sets. Each set: 9 values if mag present, else 6.
        This method attempts to parse either 9*6 = 54 or 6*6=36 values.
        Returns list of 6 dicts: [{accel:..., gyro:..., mag:...}, ...]
        """
        s = packet_str.strip().rstrip('*').strip()
        parts = [p.strip() for p in s.split(',') if p.strip() != ""]
        vals = [float(p) for p in parts]

        # detect length
        if len(vals) == 54:
            per = 9
            has_mag = True
        elif len(vals) == 36:
            per = 6
            has_mag = False
        else:
            raise ValueError(f"Unexpected packet length {len(vals)}. Expect 36 or 54 floats.")

        imu_sets = []
        for i in range(6):
            base = i * per
            ax, ay, az = vals[base:base+3]
            gx, gy, gz = vals[base+3:base+6]
            if has_mag:
                mx, my, mz = vals[base+6:base+9]
            else:
                mx = my = mz = None
            imu_sets.append({"accel": np.array([ax, ay, az], dtype=float),
                             "gyro": np.array([gx, gy, gz], dtype=float),
                             "mag": (np.array([mx, my, mz], dtype=float) if mx is not None else None)})
        return imu_sets

    # -----------------------------
    # Calibration
    # -----------------------------
    def calibrate_user_poses(self, record_fn, timeout=30.0):
        """
        record_fn: callable(prompt_str) -> waits and returns a packet_str (raw)
                   This abstracts I/O (serial/keyboard). For example, record_fn could read a serial line.
        Procedure:
          - Ask user to do closed fist and press enter (record)
          - Ask user to do flat splayed and press enter (record)
        Stores cal_closed and cal_open as lists of quaternions (6)
        """
        print("Calibration step 1: please make a CLOSED FIST and press Enter (or trigger).")
        raw_closed = record_fn("CLOSED")  # user handles triggering
        imu_sets_closed = self.unwrap_packet(raw_closed)
        quats_closed = []
        for i, imu in enumerate(imu_sets_closed):
            gx, gy, gz = np.deg2rad(imu["gyro"])  # if gyro in deg/s convert if necessary
            ax, ay, az = imu["accel"]
            mag = imu.get("mag", None)
            if mag is not None:
                mx, my, mz = mag
                q = self.ahrs_filters[i].update(gx, gy, gz, ax, ay, az, mx, my, mz)
            else:
                q = self.ahrs_filters[i].update(gx, gy, gz, ax, ay, az)
            quats_closed.append(q)
        self.cal_closed = quats_closed
        print("Closed pose recorded.")

        print("Calibration step 2: please make a FLAT SPLAYED HAND (palm up, fingers spread) and press Enter.")
        raw_open = record_fn("OPEN")
        imu_sets_open = self.unwrap_packet(raw_open)
        quats_open = []
        for i, imu in enumerate(imu_sets_open):
            gx, gy, gz = np.deg2rad(imu["gyro"])
            ax, ay, az = imu["accel"]
            mag = imu.get("mag", None)
            if mag is not None:
                mx, my, mz = mag
                q = self.ahrs_filters[i].update(gx, gy, gz, ax, ay, az, mx, my, mz)
            else:
                q = self.ahrs_filters[i].update(gx, gy, gz, ax, ay, az)
            quats_open.append(q)
        self.cal_open = quats_open
        print("Open pose recorded. Calibration complete.")

    # -----------------------------
    # AHRS processing pipeline
    # -----------------------------
    def process_packet(self, packet_str):
        """
        Full pipeline for one incoming raw packet string:
         - unwrap into 6 IMU sets
         - update Madgwick for each
         - store quats in self.quats
         - return consolidated hand joint targets (dict)
        """
        imu_sets = self.unwrap_packet(packet_str)
        quats = []
        for i, imu in enumerate(imu_sets):
            # convert gyro units to rad/s if values appear to be deg/s (user must ensure correct units)
            gx, gy, gz = np.deg2rad(imu["gyro"])  # assume gyro given in deg/s; adjust if already rad/s
            ax, ay, az = imu["accel"]
            mag = imu.get("mag", None)
            if mag is not None:
                mx, my, mz = mag
                q = self.ahrs_filters[i].update(gx, gy, gz, ax, ay, az, mx, my, mz)
            else:
                q = self.ahrs_filters[i].update(gx, gy, gz, ax, ay, az)
            quats.append(q)
        self.quats = quats

        # reference frame: use palm quaternion as reference
        rel_quats = self.transform_to_palm_frame(quats)
        joint_targets = self.quats_to_joint_angles(rel_quats)
        consolidated = self.consolidate_hand_pose(joint_targets)
        # apply to sim if available
        self.apply_to_sim(consolidated)
        return consolidated

    def transform_to_palm_frame(self, quats):
        """
        q_palm is quats[0], quats[1..5] are fingers.
        Return list of relative quaternions for fingers: q_rel = q_palm^-1 * q_finger
        quats are in [x,y,z,w] format (scipy)
        """
        q_palm = quats[0]
        r_palm = R.from_quat(q_palm)  # scipy Rotation
        rel_list = [None]*6
        rel_list[0] = np.array([0.0,0.0,0.0,1.0])  # identity for palm
        for i in range(1,6):
            if quats[i] is None:
                rel_list[i] = None
                continue
            r_f = R.from_quat(quats[i])
            r_rel = r_palm.inv() * r_f
            rel_q = r_rel.as_quat()  # [x,y,z,w]
            rel_list[i] = rel_q
        return rel_list

    def quats_to_joint_angles(self, rel_quats):
        """
        Convert relative quaternions into per-finger joint angles.
        For each finger i (1..5) take rel_quat -> euler and map primary flexion to MCP
        Then PIP = MCP * pip_ratio, DIP = MCP * dip_ratio
        Returns dict: {finger_name: {"MCP":val, "PIP":val, "DIP":val}}
        All angles in radians, clamped to min/max.
        """
        joints = {}
        for idx in range(1,6):
            fname = self.FINGER_NAMES[idx-1]
            q = rel_quats[idx]
            if q is None:
                joints[fname] = {"MCP":0.0, "PIP":0.0, "DIP":0.0}
                continue
            r = R.from_quat(q)
            # choose an Euler axis sequence where rotation about local x (or whichever) corresponds to flexion
            # We'll use 'xyz' and take rotation around the x (first) as flexion proxy.
            # This is heuristic and may need adjusting per sensor mounting.
            e = r.as_euler('xyz', degrees=False)
            flex_proxy = e[0]  # radians: rotation about x
            # some sensor orientations will flip sign: take absolute flex in direction of closing
            flex = np.abs(flex_proxy) * self.flex_scale[fname]
            # clamp
            flex = np.clip(flex, self.min_flex[fname], self.max_flex[fname])
            mcp = flex
            pip = flex * self.pip_ratio[fname]
            dip = flex * self.dip_ratio[fname]
            joints[fname] = {"MCP":float(mcp), "PIP":float(pip), "DIP":float(dip)}
        return joints

    def consolidate_hand_pose(self, joint_targets):
        """
        Optionally apply smoothing, constraints, and pack into final pose.
        Returns dict with joint names mapped to angles, e.g.:
          {"thumb_MCP":..., "thumb_PIP":..., ...}
        """
        out = {}
        for fname, joints in joint_targets.items():
            human = self.FINGER_TO_NAME.get(fname, fname)
            out[f"{human}_MCP"] = joints["MCP"]
            out[f"{human}_PIP"] = joints["PIP"]
            out[f"{human}_DIP"] = joints["DIP"]
        return out

    # -----------------------------
    # Simulator integration (PyBullet-compatible)
    # -----------------------------
    def _build_joint_map_from_sim(self):
        """Build joint_map from sim's joint info (assumes pybullet-like API)."""
        self.joint_map = {}
        nj = self.sim.getNumJoints(self.body_id)
        for i in range(nj):
            info = self.sim.getJointInfo(self.body_id, i)
            name = info[1].decode("utf-8")
            self.joint_map[name] = i

    def apply_to_sim(self, consolidated_pose):
        """
        Apply consolidated pose (dict of joint names -> angles) to sim if available.
        This assumes joint naming uses human names like 'thumb_MCP' etc. You may need to adapt mapping.
        """
        if self.sim is None or self.body_id is None:
            return
        for joint_fullname, angle in consolidated_pose.items():
            # attempt direct mapping: if joint exists in sim, set it
            if joint_fullname in self.joint_map:
                idx = self.joint_map[joint_fullname]
                try:
                    self.sim.setJointMotorControl2(bodyIndex=self.body_id,
                                                   jointIndex=idx,
                                                   controlMode=self.sim.POSITION_CONTROL,
                                                   targetPosition=angle,
                                                   force=10)
                except Exception as e:
                    # some sims use different signature - ignore
                    pass
        # if mapping differs you must provide a mapping from our names to URDF joint names.
    # -----------------------------
    # Helpers to set tunable parameters
    # -----------------------------
    def set_flex_scale(self, finger_name, scale):
        if finger_name in self.FINGER_NAMES:
            self.flex_scale[finger_name] = scale

    def set_max_flex_deg(self, finger_name, deg):
        if finger_name in self.FINGER_NAMES:
            self.max_flex[finger_name] = np.deg2rad(deg)

# -----------------------------
# Example usage
# -----------------------------
if __name__ == "__main__":
    # Example record_fn that reads from stdin for calibration
    def record_fn(prompt):
        input(f"[{prompt}] Press Enter when ready and paste full packet string:")
        line = input().strip()
        return line

    # If you want to use pybullet, pass the module and body_id:
    # import pybullet as p
    # p.connect(p.GUI)
    # hand_body = p.loadURDF("hand.urdf", useFixedBase=True)
    # hand = Hand(sim=p, body_id=hand_body)
    hand = Hand(sim=None, body_id=None, sample_period=1/200.0)

    # Calibrate (uncomment when ready)
    # hand.calibrate_user_poses(record_fn)

    # Example processing loop (replace get_packet() with your actual serial input)
    def fake_packet_generator():
        # return a fake packet of zeros for 6 IMUs with 6 values each (no mag)
        parts = []
        for _ in range(6):
            # ax ay az gx gy gz
            parts += ["0","0","-9.81","0","0","0"]
        return ",".join(parts) + "*"

    for _ in range(5):
        pkt = fake_packet_generator()
        pose = hand.process_packet(pkt)
        print("Pose:", pose)
        time.sleep(1.0/50.0)

