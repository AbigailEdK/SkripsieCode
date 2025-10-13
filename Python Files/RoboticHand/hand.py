import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation as R


class Hand:
    """
    * Represents a human hand modeled from IMU sensor data using Madgwick filters.
    * Handles calibration, orientation tracking, and conversion to joint angles.
    """

    FINGER_NAMES = ["F1", "F2", "F3", "F4", "F5"]
    FINGER_TO_NAME = {"F1": "pinkie", "F2": "ring", "F3": "middle", "F4": "index", "F5": "thumb"}

    def __init__(self, sample_rate: float, debug: bool = False):
        self.debug = debug
        self.sample_rate = sample_rate

        # === JOINT MAPPINGS ===
        self.right_hand_joints = {
            # > WRIST
            39: "right_wrist_rotation",
            40: "right_wrist_flexion",
            # > INDEX (F4)
            41: "right_index_proximal",
            42: "right_index_inter",
            43: "right_index_distal",
            # > MIDDLE (F3)
            44: "right_middle_proximal",
            45: "right_middle_inter",
            46: "right_middle_distal",
            # > RING (F2)
            47: "right_ring_proximal",
            48: "right_ring_inter",
            49: "right_ring_distal",
            # > PINKIE (F1)
            50: "right_pinky_proximal",
            51: "right_pinky_inter",
            52: "right_pinky_distal",
            # > THUMB (F5)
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
            "F1": [1.2, 0.8, 0.5], # Pinkie - proximal, inter, distal
            "F2": [1.5, 1.0, 0.6], # Ring - proximal, inter, distal
            "F3": [1.5, 1.0, 0.6], # Middle - proximal, inter, distal   
            "F4": [1.5, 1.0, 0.6], # Index - proximal, inter, distal
            "F5": [1.0, 1.2, 0.8]  # Thumb - rotation, proximal, distal
        }

        # === SCALING ===
        self.wrist_scale = 0.015
        self.finger_scale = 0.01

        # === FILTERS ===
        self.madgwickPalm = Madgwick(frequency=sample_rate)
        self.madgwickFingers = [Madgwick(frequency=sample_rate) for _ in range(5)]

        # === STATE VARIABLES ===
        self.euler = [np.zeros(3)] * 6

        # > Anchor quaternion from calibration (Does not change after calibration)
        self.palmQuat_Calibrated = np.array([1, 0, 0, 0], dtype=np.float64)
        self.palmQuat_Calibrated_RotObj = R.from_quat(self.palmQuat_Calibrated)
        self.palmQuat_Calibrated_RotObj_inv = self.palmQuat_Calibrated_RotObj.inv()

        self.fingerQuats_Calibrated = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_Calibrated_RotObj = [R.from_quat(q) for q in self.fingerQuats_Calibrated]
        self.fingerQuats_Calibrated_RotObj_inv = [r.inv() for r in self.fingerQuats_Calibrated_RotObj]

        # > Current incoming palm quaternion, in world frame
        self.palmQuat_WorldFrame = np.array([1, 0, 0, 0], dtype=np.float64)

        # > Updated current palm quaternion into calibrated frame
        self.palmQuat_CalibratedFrame = np.array([1, 0, 0, 0], dtype=np.float64)
        self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame)
        self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()

        # > Current incoming finger quaternions, in world frame
        self.fingerQuats_WorldFrame = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        
        # > Updated current finger quaternions into calibrated frame
        self.fingerQuats_CalibratedFrame = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_CalibratedFrame_RotObj = [R.from_quat(q) for q in self.fingerQuats_CalibratedFrame]
        self.fingerQuats_CalibratedFrame_RotObj_inv = [r.inv() for r in self.fingerQuats_CalibratedFrame_RotObj]    


        # === CALIBRATION ===
        self.SplayPosEuler = [None] * 6 # Euler angles for palm + fingers in splay position
        self.FistPosEuler = [None] * 6  # Euler angles for palm + fingers in fist position
        self.calibrated = False         # Flag indicating if calibration has been done

    # --------------------------------------------------------
    # ----------------- CALIBRATION ROUTINES -----------------
    # --------------------------------------------------------
    #  * Calibrate hand using splay and fist positions.
    def calibrate(self, splaySamples, fistSamples):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > splaySamples: np.ndarray of shape (N, 39) - samples for splay position
        #| > fistSamples: np.ndarray of shape (N, 39) - samples for fist position
        #|
        #| Returns: 
        #| --------
        #| > None; updates internal calibration state  
        #| ============================================================================== 

        # > Set splay position Euler angles for reference
        self.SplayPosEuler = self._average_to_euler(splaySamples) 
        
        # > Set anchor palm quaternion for calibrated frame
        self.palmQuat_Calibrated = self.palmQuat_WorldFrame.copy() 
        self.palmQuat_RotObj = R.from_quat(self.palmQuat_Calibrated)
        self.palmQuat_Calibrated_RotObj_inv = self.palmQuat_RotObj.inv()

        self.fingerQuats_Calibrated = [q.copy() for q in self.fingerQuats_WorldFrame]
        self.fingerQuats_Calibrated_RotObj = [R.from_quat(q) for q in self.fingerQuats_Calibrated]

        # > Set fist position Euler angles for reference
        self.FistPosEuler = self._average_to_euler(fistSamples)

        # > Mark as calibrated
        self.calibrated = True
        
        if self.debug:
            print("Hand calibration complete.")

    # * Convert averaged frame samples to Euler angles.
    def _average_to_euler(self, samples):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > samples: np.ndarray of shape (N, 39) - multiple samples to average
        #| 
        #| Returns: 
        #| --------
        #| > eulers: list of 6 np.ndarrays - averaged Euler angles for palm + fingers
        #| ==============================================================================

        # > Compute the average of the samples, column-wise
        averaged = np.mean(np.array(samples), axis=0)

        # > Process the averaged frame into Palm and Fingers and update quaternions
        self._process_packet(averaged)

        return self._madg_to_euler()
    
    # * Re-anchor the calibrated frame to current hand position.
    def reanchor_splay(self):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > Current hand position is taken as new splay anchor; must be in splay position.
        #| 
        #| Returns: 
        #| --------
        #| > None; updates internal calibration state.
        #| ==============================================================================

        # > Reset calibrated palm quaternion
        self.palmQuat_Calibrated = self.palmQuat_WorldFrame.copy()
        self.palmQuat_Calibrated_RotObj = R.from_quat(self.palmQuat_Calibrated)
        self.palmQuat_Calibrated_RotObj_inv = self.palmQuat_Calibrated_RotObj.inv()

        # > Reset calibrated finger quaternions
        self.fingerQuats_Calibrated = [q.copy() for q in self.fingerQuats_WorldFrame]
        self.fingerQuats_Calibrated_RotObj = [R.from_quat(q) for q in self.fingerQuats_Calibrated]
        self.fingerQuats_Calibrated_RotObj_inv = [r.inv() for r in self.fingerQuats_Calibrated_RotObj]

        # > Mark as calibrated
        self.calibrated = True

        if self.debug:
            print("Splay re-anchored: calibrated hand position reset.")


    # --------------------------------------------------------
    # -------------- SENSOR PROCESSING ROUTINES --------------
    # --------------------------------------------------------
    # * Process incoming raw sensor data frame.
    def _process_packet(self, frame):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > frame: list or np.ndarray of length 39 - flattened sensor data for palm + fingers
        #|
        #| Returns: 
        #| --------
        #| > None; updates internal state with new sensor data
        #| ==============================================================================
        
        try:
            P, fingers = self._unwrap_packet(frame)
            if np.any(np.isnan(P)) or np.all(P == 0):
                if self.debug: print("Invalid palm data")
                return

            self._update_madgwick(P, fingers)

        except Exception as e:
            if self.debug: print(f"Error processing packet: {e}")

    # * Split a single flattened data frame into palm and 5 finger arrays.
    def _unwrap_packet(self, vals):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > vals: list or np.ndarray of length 39 - flattened sensor data for palm + fingers
        #|
        #| Returns: 
        #| --------
        #| > P: np.ndarray of shape (9,) - palm sensor data [ax, ay, az, gx, gy, gz, mx, my, mz]
        #| > fingers: np.ndarray of shape (5, 6) - finger sensor data for 5 fingers [ax, ay, az, gx, gy, gz]
        #| ==============================================================================
        
        """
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

    # --------------------------------------------------------
    # -------------- QUATERNION UPDATE ROUTINES --------------
    # --------------------------------------------------------
    # * Update Madgwick filters and quaternions for palm and fingers.
    def _update_madgwick(self, palmRaw, fingersRaw):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > palmRaw: np.ndarray of shape (9,) - palm sensor data [ax, ay, az, gx, gy, gz, mx, my, mz]
        #| > fingersRaw: np.ndarray of shape (5, 6) - finger sensor data for 5 fingers [ax, ay, az, gx, gy, gz]
        #|
        #| Returns: 
        #| --------
        #| > None; updates internal quaternions with new sensor data
        #| ==============================================================================

        # > Freeze if motion is tiny (to avoid drift)
        gyr_norm = np.linalg.norm(palmRaw[3:6]) # overall rate of rotation of the palm.
        acc_norm = np.linalg.norm(palmRaw[:3])  # overall strength of acceleration on the palm.

        if gyr_norm < 0.05 and abs(acc_norm-1.0) < 0.05:
            # > Skip update for very small motion
            return

        # > Update palm
        acc, gyr, mag = palmRaw[:3], palmRaw[3:6], palmRaw[6:9]
        
        # > Skip Mag update if mag data suspicious
        if np.linalg.norm(mag) < 0.1 or np.linalg.norm(mag) > 2:
            self.palmQuat_WorldFrame = self.madgwickPalm.updateIMU(self.palmQuat_WorldFrame, gyr, acc)
        else:
            self.palmQuat_WorldFrame = self.madgwickPalm.updateMARG(self.palmQuat_WorldFrame, gyr, acc, mag)

        # > Update fingers 
        for i in range(5):
            a, g = fingersRaw[i, :3], fingersRaw[i, 3:]
            if np.linalg.norm(g) < 0.05 and np.linalg.norm(a) < 0.05:
                continue  # Skip if no motion
            self.fingerQuats_WorldFrame[i] = self.madgwickFingers[i].updateIMU(self.fingerQuats_WorldFrame[i], g, a)

        # > Update all quats to calibrated frame 
        self._update_all_quats()

    # * Update palm quaternion relative to calibrated frame.
    def _updatePalm(self):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > None
        #|
        #| Returns: 
        #| --------
        #| > None; updates internal palm quaternion to calibrated frame
        #| ==============================================================================

        if self.calibrated:
            # > Convert to calibrated frame
            palm_rot = R.from_quat(self.palmQuat_WorldFrame)
            new_rot = self.palmQuat_Calibrated_RotObj_inv * palm_rot
            
            self.palmQuat_CalibratedFrame = new_rot.as_quat()
            self.palmQuat_CalibratedFrame_RotObj = new_rot
            self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()
        else:
            self.palmQuat_CalibratedFrame = self.palmQuat_WorldFrame.copy()

    # * Update finger quaternions relative to calibrated palm and their own calibration.
    def _updateFingers(self):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > None
        #|
        #| Returns: 
        #| --------
        #| > None; updates internal finger quaternions to calibrated frame
        #| ==============================================================================

        for i in range(5):
            finger_rot_world = R.from_quat(self.fingerQuats_WorldFrame[i])
            
            if self.calibrated:
                # > Current palm and finger in world frame
                palm_rot_world = R.from_quat(self.palmQuat_WorldFrame)
                
                # > Calibrated palm and finger orientations (recorded at calibration time)
                palm_rot_calib = R.from_quat(self.palmQuat_Calibrated)
                finger_rot_calib = R.from_quat(self.fingerQuats_Calibrated[i])
                
                # > Transform current finger orientation into calibrated palm frame
                # > Step 1: express current finger orientation relative to current palm
                finger_rel_to_palm = palm_rot_world.inv() * finger_rot_world
                
                # > Step 2: express that relative rotation in the *calibrated* palm frame
                new_rot = palm_rot_calib * finger_rel_to_palm * finger_rot_calib.inv()
                
                # > Save updated quaternions
                self.fingerQuats_CalibratedFrame[i] = new_rot.as_quat()
                self.fingerQuats_CalibratedFrame_RotObj[i] = new_rot
                self.fingerQuats_CalibratedFrame_RotObj_inv[i] = new_rot.inv()
            else:
                # > Before calibration, just copy world-frame quats
                self.fingerQuats_CalibratedFrame[i] = self.fingerQuats_WorldFrame[i].copy()

    # * Update all quaternions (palm + fingers) to calibrated frame.
    def _update_all_quats(self):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > None
        #|
        #| Returns: 
        #| --------
        #| > None; updates internal palm and finger quaternions to calibrated frame
        #| ==============================================================================

        self._updatePalm()
        self._updateFingers()

    # -------------------------------------------------------
    # -------------- EULER CONVERSION ROUTINES --------------
    # -------------------------------------------------------
    # * Compute Euler angles for palm + fingers relative to palm with smoothing and deadband.
    def _madg_to_euler(self):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > None
        #|
        #| Returns: 
        #| --------
        #| > self.eulers: list of 6 np.ndarrays - Euler angles for palm + fingers [roll, pitch, yaw]
        #| ==============================================================================

        eulers = [None] * 6
        try:
            eulers[0] = self.palmQuat_CalibratedFrame_RotObj.as_euler('YXZ', degrees=True) # yaw, pitch, roll

            for i in range(5):
                rel_rot = self.palmQuat_CalibratedFrame_RotObj.inv() * self.fingerQuats_CalibratedFrame_RotObj[i]
                eulers[i + 1] = rel_rot.as_euler('YXZ', degrees=True)

            self._smooth_euler(eulers)

        except Exception as e:
            if self.debug:
                print(f"Error computing Euler: {e}")
            self.euler = [np.zeros(3)] * 6

        return self.euler

    # * Apply smoothing and deadband to Euler angles to reduce jitter.
    def _smooth_euler(self, eulers, alpha=0.5):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > eulers: list of 6 np.ndarrays - new Euler angles for palm + fingers [roll, pitch, yaw]
        #| > alpha: float - smoothing factor (0 < alpha < 1)
        #|
        #| Returns: 
        #| --------
        #| > None; updates internal smoothed Euler angles
        #| ==============================================================================
        alpha = 0.2     # smoothing factor
        deadband = 0.5  # degrees

        for i in range(6):
            if self.euler[i] is None:
                self.euler[i] = eulers[i]
            else:
                # > Prevent 180° wraparound 
                diff = np.abs(eulers[i] - self.euler[i])
                eulers[i][diff > 180] -= np.sign(eulers[i][diff > 180]) * 360

                # > Apply smoothing (lowpass filter)
                smoothed = alpha * np.array(eulers[i]) + (1 - alpha) * np.array(self.euler[i])

                # > Apply deadband: ignore tiny changes
                delta = np.abs(smoothed - self.euler[i])
                smoothed[delta < deadband] = self.euler[i][delta < deadband]

                self.euler[i] = smoothed

    # --------------------------------------------------------
    # ---------------- JOINT MAPPING ROUTINES ----------------
    # --------------------------------------------------------
    # * Convert current frame to joint angles for animation rig.
    def frame_to_joint_angles(self, frame):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > frame: list or np.ndarray of length 39 - flattened sensor data for palm + fingers 
        #|
        #| Returns: 
        #| --------
        #| > joint_angles: dict - mapping of joint indices to angles in radians 
        #| ==============================================================================

        self._process_packet(frame)
        euler_angles = self._madg_to_euler()

        if not self.calibrated:
            return self._fallback_joint_mapping(euler_angles)

        joint_angles = {}
        palm_roll, palm_yaw, palm_pitch = euler_angles[0]
        if abs(palm_roll) < 2: palm_roll = 0
        if abs(palm_pitch) < 2: palm_pitch = 0

        joint_angles[39] = np.clip(-np.radians(palm_roll) * 0.5, -1, 1) # wrist rotation
        joint_angles[40] = np.clip(-np.radians(palm_pitch) * 0.3, -1, 1)   # wrist flexion

        for i, fname in enumerate(self.FINGER_NAMES):
            _, _, pitch = euler_angles[i + 1]
            pitch_rad = np.radians(pitch)
            if abs(pitch_rad) < 0.03: pitch_rad = 0

            joints = self.finger_joint_mapping[fname]
            ranges = self.joint_ranges[fname]

            if fname == "F5":
                # > Nonlinear scaling for thumb rotation
                thumb_flex = np.clip(np.sign(pitch_rad) * (abs(pitch_rad) ** 1.3) * 2.0, -1, 1)
                joint_angles[joints[0]] = thumb_flex

                # > Optional: you can still scale the other two thumb joints linearly or adjust as needed
                joint_angles[joints[1]] = np.clip(-pitch_rad * 2.0, 0, ranges[1])
                joint_angles[joints[2]] = np.clip(-pitch_rad * 1.5, 0, ranges[2])
            else:
                flexion = np.clip(pitch_rad * 2.0, 0, 1)
                joint_angles[joints[0]] = flexion * ranges[0]
                joint_angles[joints[1]] = flexion * ranges[1]
                joint_angles[joints[2]] = flexion * ranges[2]

        # # ------------------------
        # # Temporal smoothing step
        # # ------------------------
        # if not hasattr(self, 'prev_joint_angles'):
        #     self.prev_joint_angles = joint_angles.copy()
        # else:
        #     for j in joint_angles:
        #         joint_angles[j] = 0.3 * joint_angles[j] + 0.7 * self.prev_joint_angles.get(j, joint_angles[j])
        #     self.prev_joint_angles = joint_angles.copy()

        # ------------------------
        # Return only the requested finger, or palm if None
        # ------------------------
        # finger = "F1"  # Pinkie
        # finger = "F2"  # Ring
        # finger = "F3"  # Middle
        # finger = "F4"  # Index
        # finger = "F5"  # Thumb
        # finger = None  # Palm

        # if finger is None:
        #     # Return only the palm
        #     return {39: joint_angles[39], 40: joint_angles[40]}
        # elif finger in self.FINGER_NAMES:
        #     # Return both palm + selected finger
        #     finger_joints = self.finger_joint_mapping[finger]
        #     result = {39: joint_angles[39], 40: joint_angles[40]}  # include palm
        #     result.update({k: joint_angles[k] for k in finger_joints})
        #     return result
        # else:
        #     raise ValueError(f"Unknown finger '{finger}'. Choose from {self.FINGER_NAMES}.")

        return joint_angles

    # * Simple fallback joint mapping when calibration data not available.
    def _fallback_joint_mapping(self, eulers):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > eulers: list of 6 np.ndarrays - Euler angles for palm + fingers [roll, pitch, yaw] 
        #|
        #| Returns: 
        #| --------
        #| > joints: dict - mapping of joint indices to angles in radians
        #| ==============================================================================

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

    # --------------------------------------------------------
    # ------------------ STATUS & UTILITIES ------------------
    # --------------------------------------------------------
    # * Get current Euler angles as dictionary.
    def getEuler(self):
        return {
            "Palm": self.euler[0],
            "Fingers": {name: self.euler[i + 1] for i, name in enumerate(self.FINGER_NAMES)}
        }

    # * Get current quaternions as dictionary.
    def getQuats(self):
        return {
            "Palm": self.palmQuat_CalibratedFrame,
            "Fingers": {name: self.fingerQuats_CalibratedFrame[i] for i, name in enumerate(self.FINGER_NAMES)}
        }

    # * Get calibration status and ranges.
    def get_calibration_status(self):
        if not self.calibrated:
            return "Not calibrated"
        msg = "Calibration ranges:\n"
        for i, name in enumerate(["Palm"] + self.FINGER_NAMES):
            s, f = np.array(self.SplayPosEuler[i]), np.array(self.FistPosEuler[i])
            msg += f"{name}: Pitch range = {(s[1] - f[1]):.2f}°\n"
        return msg
