import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation as R


class Hand:
    """
    Represents a human hand modeled from IMU sensor data using Madgwick filters.
    Handles calibration, orientation tracking, and conversion to joint angles.
    """

    FINGER_NAMES = ["F1", "F2", "F3", "F4", "F5"]
    FINGER_TO_NAME = {"F1": "pinkie", "F2": "ring", "F3": "middle", "F4": "index", "F5": "thumb"}

    def __init__(self, sample_rate: float, debug: bool = False):
        self.debug = debug
        self.sample_rate = sample_rate

        # === JOINT MAPPINGS ===
        self.right_hand_joints = {
            # WRIST
            39: "right_wrist_rotation",
            40: "right_wrist_flexion",
            # INDEX (F4)
            41: "right_index_proximal",
            42: "right_index_inter",
            43: "right_index_distal",
            # MIDDLE (F3)
            44: "right_middle_proximal",
            45: "right_middle_inter",
            46: "right_middle_distal",
            # RING (F2)
            47: "right_ring_proximal",
            48: "right_ring_inter",
            49: "right_ring_distal",
            # PINKIE (F1)
            50: "right_pinky_proximal",
            51: "right_pinky_inter",
            52: "right_pinky_distal",
            # THUMB (F5)
            53: "right_thumb_rotation",
            54: "right_thumb_proximal",
            55: "right_thumb_distal"
        }

        self.finger_joint_mapping = {
            "F1": [50, 51, 52],  # Pinkie
            "F2": [47, 48, 49],  # Ring
            "F3": [44, 45, 46],  # Middle
            "F4": [41, 42, 43],  # Index
            "F5": [53, 54, 55]   # Thumb 
        }

        # === JOINT RANGES ===
        self.joint_ranges = {
            "F1": [1.2, 0.8, 0.5],
            "F2": [1.5, 1.0, 0.6],
            "F3": [1.5, 1.0, 0.6],
            "F4": [1.5, 1.0, 0.6],
            "F5": [1.0, 1.2, 0.8]
        }

        # === SCALING ===
        self.wrist_scale = 0.015
        self.finger_scale = 0.01

        # === STATE VARIABLES ===
        self.euler = [np.zeros(3)] * 6
        self.palmQuat = np.array([1, 0, 0, 0], dtype=np.float64)
        self.fingerQuats = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]

        # === FILTERS ===
        self.madgwickPalm = Madgwick(frequency=sample_rate)
        self.madgwickFingers = [Madgwick(frequency=sample_rate) for _ in range(5)]

        # === CALIBRATION ===
        self.SplayPosEuler = [None] * 6
        self.FistPosEuler = [None] * 6
        self.calibrated = False

    # -------------------------------------------------------
    # --- CALIBRATION ---
    # -------------------------------------------------------
    def calibrate(self, splaySamples, fistSamples):
        """Calibrate splay and fist positions."""
        self.SplayPosEuler = self._average_to_euler(splaySamples)
        self.FistPosEuler = self._average_to_euler(fistSamples)
        self.calibrated = True
        
        if self.debug:
            print("Hand calibration complete.")

    def _average_to_euler(self, samples):
        """Convert averaged frame samples to Euler angles."""
        averaged = np.mean(np.array(samples), axis=0)
        self._process_packet(averaged)
        return self._madg_to_euler()

    # -------------------------------------------------------
    # --- SENSOR PROCESSING ---
    # -------------------------------------------------------
    def _process_packet(self, frame):
        """Validate and process raw sensor data frame."""
        try:
            P, fingers = self._unwrap_packet(frame)
            if np.any(np.isnan(P)) or np.all(P == 0):
                if self.debug: print("Invalid palm data")
                return

            self._update_madgwick(P, fingers)

        except Exception as e:
            if self.debug: print(f"Error processing packet: {e}")

    def _unwrap_packet(self, vals):
        """
        Split a single flattened data frame into palm and 5 finger arrays.
        ------------------------------------------------------------------
        P = [ax, ay, az, gx, gy, gz, mx, my, mz]  # Palm
        fingers = [
            [ax, ay, az, gx, gy, gz],  # F1 (pinkie)
            [ax, ay, az, gx, gy, gz],  # F2 (ring)
            [ax, ay, az, gx, gy, gz],  # F3 (middle)
            [ax, ay, az, gx, gy, gz],  # F4 (index)
            [ax, ay, az, gx, gy, gz],  # F5 (thumb)
        ]
        """

        vals = np.array(vals)
        P = vals[0:9]
        fingers = vals[9:].reshape(5, 6)

        return P, fingers

    def _update_madgwick(self, palmRaw, fingersRaw):
        # --- Freeze if motion is tiny ---
        gyr_norm = np.linalg.norm(palmRaw[3:6]) # overall rate of rotation of the palm.
        acc_norm = np.linalg.norm(palmRaw[:3])  #  overall strength of acceleration on the palm.

        if gyr_norm < 0.05 and abs(acc_norm-1.0) < 0.05:
            # Skip update for very small motion
            return

        # --- Update palm ---
        acc, gyr, mag = palmRaw[:3], palmRaw[3:6], palmRaw[6:9]
        # --- Skip Mag update if mag data suspicious ---
        if np.linalg.norm(mag) < 0.1 or np.linalg.norm(mag) > 2:
            self.palmQuat = self.madgwickPalm.updateIMU(self.palmQuat, gyr, acc)
        else:
            self.palmQuat = self.madgwickPalm.updateMARG(self.palmQuat, gyr, acc, mag)

        # --- Update fingers ---
        for i in range(5):
            a, g = fingersRaw[i, :3], fingersRaw[i, 3:]
            if np.linalg.norm(g) < 0.05 and np.linalg.norm(a) < 0.05:
                continue  # Skip if no motion
            self.fingerQuats[i] = self.madgwickFingers[i].updateIMU(self.fingerQuats[i], g, a)


    # -------------------------------------------------------
    # --- EULER CONVERSION ---
    # -------------------------------------------------------
    def _madg_to_euler(self):
        """Compute Euler angles for palm + fingers relative to palm with smoothing and deadband."""
        eulers = [None] * 6
        try:
            palm_rot = R.from_quat(self.palmQuat)
            eulers[0] = palm_rot.as_euler('ZYX', degrees=True)

            palm_inv = palm_rot.inv()
            for i in range(5):
                rel_rot = palm_inv * R.from_quat(self.fingerQuats[i])
                eulers[i + 1] = rel_rot.as_euler('ZYX', degrees=True)

            self._smooth_euler(eulers)

        except Exception as e:
            if self.debug:
                print(f"Error computing Euler: {e}")
            self.euler = [np.zeros(3)] * 6

        return self.euler

    def _smooth_euler(self, eulers, alpha=0.5):
        # --- smoothing & deadband ---
        alpha = 0.2  # smoothing factor -- higher = more smoothing; lower = more responsive
        deadband = 0.5  # degrees: changes smaller than this are ignored

        for i in range(6):
            if self.euler[i] is None:
                self.euler[i] = eulers[i]
            else:
                # apply smoothing (simple lowpass filter)
                smoothed = alpha * np.array(eulers[i]) + (1 - alpha) * np.array(self.euler[i])
                
                # apply deadband: ignore tiny changes
                delta = np.abs(smoothed - self.euler[i])
                smoothed[delta < deadband] = self.euler[i][delta < deadband]
                
                self.euler[i] = smoothed


    # -------------------------------------------------------
    # --- JOINT MAPPING ---
    # -------------------------------------------------------
    def frame_to_joint_angles(self, frame):
        self._process_packet(frame)
        euler_angles = self._madg_to_euler()

        if not self.calibrated:
            return self._fallback_joint_mapping(euler_angles)

        joint_angles = {}
        palm_roll, palm_pitch, _ = euler_angles[0]
        # ignore tiny palm movements
        if abs(palm_roll) < 2: palm_roll = 0
        if abs(palm_pitch) < 2: palm_pitch = 0

        # Converts to radians, scales the motion (so the virtual palm moves less dramatically), 
        # and clips it to ±1 radian range.
        joint_angles[39] = np.clip(np.radians(palm_roll) * 0.5, -1, 1)    # 39: "right_wrist_rotation",
        joint_angles[40] = np.clip(np.radians(palm_pitch) * 0.3, -1, 1)   # 40: "right_wrist_flexion",

        for i, fname in enumerate(self.FINGER_NAMES):
            _, pitch, _ = euler_angles[i + 1]
            pitch_rad = np.radians(pitch)

            # ignore tiny finger movements
            if abs(pitch_rad) < 0.03:  # ~2 degrees
                pitch_rad = 0

            joints = self.finger_joint_mapping[fname]   # e.g. [41, 42, 43] for index
            ranges = self.joint_ranges[fname]           # e.g. [1.5, 1.0, 0.6] for index

            if fname == "F5":  # Thumb mapping
                joint_angles[joints[0]] = np.clip(pitch_rad * 0.5, -1, 1) 
                joint_angles[joints[1]] = np.clip(-pitch_rad * 2.0, 0, ranges[1]) 
                joint_angles[joints[2]] = np.clip(-pitch_rad * 1.5, 0, ranges[2]) 
            else:
                flexion = np.clip(-pitch_rad * 2.0, 0, 1)
                joint_angles[joints[0]] = flexion * ranges[0]  
                joint_angles[joints[1]] = flexion * ranges[1]
                joint_angles[joints[2]] = flexion * ranges[2]

        palm_angles = {39: joint_angles[39], 40: joint_angles[40]}
        # print(palm_angles)
        print(self.palmQuat)

        # return joint_angles
        return palm_angles  # Return only palm angles

    def _fallback_joint_mapping(self, eulers):
        """Simple fallback when calibration data not available."""
        joints = {}
        palm_roll, palm_pitch, _ = eulers[0]
        joints[39] = np.clip(palm_roll * self.wrist_scale, -1, 1)
        joints[40] = np.clip(palm_pitch * self.wrist_scale, -1, 1)

        for i, fname in enumerate(self.FINGER_NAMES):
            _, pitch, _ = eulers[i + 1]
            norm_pitch = np.clip(pitch / 90.0, 0, 1)
            j = self.finger_joint_mapping[fname]
            r = self.joint_ranges[fname]
            joints[j[0]] = norm_pitch * r[0]
            joints[j[1]] = norm_pitch * r[1]
            joints[j[2]] = norm_pitch * r[2]
        return joints

    # -------------------------------------------------------
    # --- STATUS & UTILITIES ---
    # -------------------------------------------------------
    def getEuler(self):
        """Return current Euler angles as dictionary."""
        return {
            "Palm": self.euler[0],
            "Fingers": {name: self.euler[i + 1] for i, name in enumerate(self.FINGER_NAMES)}
        }

    def getQuats(self):
        """Return current quaternions as dictionary."""
        return {
            "Palm": self.palmQuat,
            "Fingers": {name: self.fingerQuats[i] for i, name in enumerate(self.FINGER_NAMES)}
        }

    def get_calibration_status(self):
        if not self.calibrated:
            return "Not calibrated"
        msg = "Calibration ranges:\n"
        for i, name in enumerate(["Palm"] + self.FINGER_NAMES):
            s, f = np.array(self.SplayPosEuler[i]), np.array(self.FistPosEuler[i])
            msg += f"{name}: Pitch range = {(s[1] - f[1]):.2f}°\n"
        return msg
