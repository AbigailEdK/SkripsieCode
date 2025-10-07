import numpy as np
from scipy.spatial.transform import Rotation as R

class Hand:
    FINGER_NAMES = ["F1", "F2", "F3", "F4", "F5"]
    FINGER_TO_NAME = {"F1":"pinkie", "F2":"ring", "F3":"middle", "F4":"index", "F5":"thumb"}

    def __init__(self, sample_rate=None):
        # Right-hand joint mapping
        self.right_hand_joints = {
            39: "right_wrist_rotation",
            40: "right_wrist_flexion",
            41: "right_index_proximal",
            42: "right_index_inter",
            43: "right_index_distal",
            44: "right_middle_proximal",
            45: "right_middle_inter",
            46: "right_middle_distal",
            47: "right_ring_proximal",
            48: "right_ring_inter",
            49: "right_ring_distal",
            50: "right_pinky_proximal",
            51: "right_pinky_inter",
            52: "right_pinky_distal",
            53: "right_thumb_rotation",
            54: "right_thumb_proximal",
            55: "right_thumb_distal",
        }

        # Finger joint mapping for easier access
        self.finger_joint_mapping = {
            "F5": [53, 54, 55],  # thumb - rotation, proximal, distal
            "F4": [41, 42, 43],  # index
            "F3": [44, 45, 46],  # middle
            "F2": [47, 48, 49],  # ring
            "F1": [50, 51, 52]   # pinky
        }

        # Joint movement ranges (radians)
        self.joint_ranges = {
            "F5": [1.0, 1.2, 0.8],
            "F4": [1.5, 1.0, 0.6],
            "F3": [1.5, 1.0, 0.6],
            "F2": [1.5, 1.0, 0.6],
            "F1": [1.2, 0.8, 0.5]
        }

        # Scaling factors for Euler-to-joint conversion
        self.wrist_scale = 0.015
        self.finger_scale = 0.01

        # Initialize quaternions
        self.palmQuat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.fingerQuats = [np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64) for _ in range(5)]

        # Rotation objects
        self.palmRot = R.from_quat(self.palmQuat)
        self.fingerRots = [R.from_quat(q) for q in self.fingerQuats]
        self.relativeFingerRots = [R.from_quat(q) for q in self.fingerQuats]

        # Calibration
        self.SplayPosEuler = [None]*6
        self.FistPosEuler = [None]*6
        self.calibrated = False

        # Euler angles (palm + 5 fingers)
        self.euler = [None]*6

    # ----------------------------
    # Calibration
    # ----------------------------
    def _splaySet(self, splaySamples):
        samples_array = np.array(splaySamples)
        averaged = np.mean(samples_array, axis=0)
        self._processPacket(averaged)
        self._updateEuler()
        self.SplayPosEuler = self.euler.copy()

    def _fistSet(self, fistSamples):
        samples_array = np.array(fistSamples)
        averaged = np.mean(samples_array, axis=0)
        self._processPacket(averaged)
        self._updateEuler()
        self.FistPosEuler = self.euler.copy()

    def calibrate(self, splaySamples, fistSamples):
        self._splaySet(splaySamples)
        self._fistSet(fistSamples)
        self.calibrated = True
        print("Hand calibration complete")

    # ----------------------------
    # Quaternion processing
    # ----------------------------
    def _updateFingersRelative(self):
        """Compute finger rotations relative to palm."""
        palm_inv = self.palmRot.inv()
        self.relativeFingerRots = [palm_inv * R.from_quat(q) for q in self.fingerQuats]

    def _processPacket(self, frame):
        """Update palm and finger quaternions from incoming frame."""
        self._unwrapPacket(frame)
        self.palmRot = R.from_quat(self.palmQuat)
        self.fingerRots = [R.from_quat(q) for q in self.fingerQuats]
        self._updateFingersRelative()
        self._updateEuler()

    def _unwrapPacket(self, vals):
        """Convert flat list of 24 floats into palm + 5 finger quaternions."""
        if len(vals) != 24:
            raise ValueError("Expected 24 quaternion values")
        self.palmQuat = np.array(vals[0:4], dtype=np.float64)
        self.fingerQuats = [np.array(vals[4+4*i:8+4*i], dtype=np.float64) for i in range(5)]

    # ----------------------------
    # Euler conversion
    # ----------------------------
    def _updateEuler(self):
        """Convert palm + relative finger rotations to Euler angles (degrees)."""
        self.euler[0] = self.palmRot.as_euler('ZYX', degrees=True)
        for i, rel_rot in enumerate(self.relativeFingerRots):
            self.euler[i+1] = rel_rot.as_euler('ZYX', degrees=True)

    # ----------------------------
    # Finger angle normalization
    # ----------------------------
    def normalized_finger_angles(self, euler_angles):
        normalized = []
        for i in range(6):
            if self.SplayPosEuler[i] is None or self.FistPosEuler[i] is None:
                normalized.append(0.5)
                continue
            current = np.array(euler_angles[i])
            splay = np.array(self.SplayPosEuler[i])
            fist = np.array(self.FistPosEuler[i])
            pitch_range = splay[1] - fist[1]
            if abs(pitch_range) > 1e-6:
                norm_pitch = (current[1] - fist[1]) / pitch_range
            else:
                norm_pitch = 0.5
            normalized.append(np.clip(norm_pitch, 0.0, 1.0))
        return normalized

    # ----------------------------
    # Hand update and joint mapping
    # ----------------------------
    def updateHand(self, frame):
        self._processPacket(frame)
        return self.euler

    def frame_to_joint_angles(self, frame):
        euler_angles = self.updateHand(frame)
        joint_angles = {}

        # Wrist
        palm_roll, palm_pitch, palm_yaw = euler_angles[0]
        joint_angles[39] = np.clip(np.radians(palm_roll)*0.5, -1.0, 1.0)
        joint_angles[40] = np.clip(np.radians(palm_pitch)*0.3, -1.0, 1.0)

        # Fingers
        for i, finger_name in enumerate(self.FINGER_NAMES):
            finger_roll, finger_pitch, finger_yaw = euler_angles[i+1]
            joints = self.finger_joint_mapping[finger_name]
            ranges = self.joint_ranges[finger_name]
            pitch_rad = np.radians(finger_pitch)

            if finger_name == "F1":  # thumb
                joint_angles[joints[0]] = np.clip(pitch_rad*0.5, -1.0, 1.0)
                joint_angles[joints[1]] = np.clip(-pitch_rad*2.0, 0, ranges[1])
                joint_angles[joints[2]] = np.clip(-pitch_rad*1.5, 0, ranges[2])
            else:
                flexion = np.clip(-pitch_rad*2.0, 0, 1.0)
                joint_angles[joints[0]] = flexion * ranges[0]
                joint_angles[joints[1]] = flexion * ranges[1]
                joint_angles[joints[2]] = flexion * ranges[2]

        return joint_angles

    # ----------------------------
    # Accessors
    # ----------------------------
    def getEuler(self):
        return {
            "Palm": self.euler[0],
            "Fingers": {f"F{i+1}": self.euler[i+1] for i in range(5)}
        }

    def getQuats(self):
        return {
            "Palm": self.palmQuat,
            "Fingers": {f"F{i+1}": self.fingerQuats[i] for i in range(5)}
        }

    def get_calibration_status(self):
        if not self.calibrated:
            return "Not calibrated"
        status = "Calibration Ranges:\n"
        for i in range(6):
            name = "Palm" if i==0 else f"F{i}"
            splay = self.SplayPosEuler[i]
            fist = self.FistPosEuler[i]
            status += f"{name}: Pitch range = {splay[1]-fist[1]:.2f} degrees\n"
        return status
