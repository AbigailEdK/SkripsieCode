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
        self.printcounter = 0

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

        # > Track previous quaternions to keep sign continuous
        self._prev_quat = {
            'palm': self.palmQuat_WorldFrame.copy(),
            **{f"finger{i}": self.fingerQuats_WorldFrame[i].copy() for i in range(5)}
        }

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

        print("===============================================================")
        print("Splay Position Euler Angles:")
        for i, name in enumerate(["Palm"] + self.FINGER_NAMES):
            print(f"{name}: {self.SplayPosEuler[i]}")

        print("\nSplay Position Quats (World frame):")
        print(f"Palm: {self.palmQuat_WorldFrame}")
        for i, name in enumerate(self.FINGER_NAMES):    
            print(f"{name}: {self.fingerQuats_WorldFrame[i]}")

        print("\nSplay Position Quats (Calibrated frame):")
        print(f"Palm: {self.palmQuat_CalibratedFrame}")
        for i, name in enumerate(self.FINGER_NAMES):    
            print(f"{name}: {self.fingerQuats_CalibratedFrame[i]}")

        for i in range(5):
            finger_rot_world = R.from_quat(self.fingerQuats_WorldFrame[i])
            palm_rot_world = R.from_quat(self.palmQuat_WorldFrame)
            finger_rel = palm_rot_world.inv() * finger_rot_world
            print(f"Finger {i} relative rotation (Euler):", finger_rel.as_euler('xyz', degrees=True))

        # > Set fist position Euler angles for reference
        self.FistPosEuler = self._average_to_euler(fistSamples)

        # > Mark as calibrated
        self.calibrated = True
        
        print("---------------------------------------------------------------")
        print("\nFist Position Euler Angles:")
        for i, name in enumerate(["Palm"] + self.FINGER_NAMES):
            print(f"{name}: {self.FistPosEuler[i]}")

        print("\nFist Position Quats (World frame):")
        print(f"Palm: {self.palmQuat_WorldFrame}")
        for i, name in enumerate(self.FINGER_NAMES):    
            print(f"{name}: {self.fingerQuats_WorldFrame[i]}")

        print("\nFist Position Quats (Calibrated frame):")
        print(f"Palm: {self.palmQuat_CalibratedFrame}")
        for i, name in enumerate(self.FINGER_NAMES):    
            print(f"{name}: {self.fingerQuats_CalibratedFrame[i]}")

        for i in range(5):
            finger_rot_world = R.from_quat(self.fingerQuats_WorldFrame[i])
            palm_rot_world = R.from_quat(self.palmQuat_WorldFrame)
            finger_rel = palm_rot_world.inv() * finger_rot_world
            print(f"Finger {i} relative rotation (Euler):", finger_rel.as_euler('xyz', degrees=True))
        print("===============================================================")
        
        self.calculateOffsets()

        if self.debug:
            print("Hand calibration complete.")

    # * Calculate per-finger offsets from splay position for joint angle mapping.
    def calculateOffsets(self):
        #| ==============================================================================
        #| Parameters: 
        #| -----------
        #| > None; uses self.SplayPosEuler set during calibration
        #|
        #| Returns: 
        #| --------
        #| > None; updates internal joint offset state
        #| ==============================================================================

        self.jointOffsets = {}
        for i, fname in enumerate(self.FINGER_NAMES):
            offset = self.palmQuat_Calibrated_RotObj * self.fingerQuats_Calibrated_RotObj_inv[i]

            self.jointOffsets[fname] = offset.as_quat()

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

        # # > Freeze if motion is tiny (to avoid drift)
        # gyr_norm = np.linalg.norm(palmRaw[3:6]) # overall rate of rotation of the palm.
        # acc_norm = np.linalg.norm(palmRaw[:3])  # overall strength of acceleration on the palm.

        # if gyr_norm < 0.05 and abs(acc_norm-1.0) < 0.05:
        #     # > Skip update for very small motion
        #     return

        # # > Update palm
        # acc, gyr, mag = palmRaw[:3], palmRaw[3:6], palmRaw[6:9]
        
        # # > Skip Mag update if mag data suspicious
        # if np.linalg.norm(mag) < 0.1 or np.linalg.norm(mag) > 2:
        #     self.palmQuat_WorldFrame = self.madgwickPalm.updateIMU(self.palmQuat_WorldFrame, gyr, acc)
        # else:
        #     self.palmQuat_WorldFrame = self.madgwickPalm.updateMARG(self.palmQuat_WorldFrame, gyr, acc, mag)

        # # > Update fingers 
        # for i in range(5):
        #     a, g = fingersRaw[i, :3], fingersRaw[i, 3:]
        #     if np.linalg.norm(g) < 0.05 and np.linalg.norm(a) < 0.05:
        #         continue  # Skip if no motion
        #     self.fingerQuats_WorldFrame[i] = self.madgwickFingers[i].updateIMU(self.fingerQuats_WorldFrame[i], g, a)

        # # > Update all quats to calibrated frame 
        # self._update_all_quats()

        # > Don't early-return: update all sensors every frame
        acc, gyr, mag = palmRaw[:3], palmRaw[3:6], palmRaw[6:9]

        # > Palm update (use MARG only if mag sane)
        if np.linalg.norm(mag) < 0.1 or np.linalg.norm(mag) > 2:
            q_palm_new = self.madgwickPalm.updateIMU(self.palmQuat_WorldFrame, gyr, acc)
        else:
            q_palm_new = self.madgwickPalm.updateMARG(self.palmQuat_WorldFrame, gyr, acc, mag)

        # > Normalize & continuity (implement continuity in snippet B)
        # q_palm_new = q_palm_new / np.linalg.norm(q_palm_new)
        q_palm_new = self._ensure_quat_continuity(q_palm_new, 'palm')
        self.palmQuat_WorldFrame = q_palm_new

        # > Fingers: always call updateIMU (even if small motion)
        for i in range(5):
            a, g = fingersRaw[i, :3], fingersRaw[i, 3:]
            # > Always update IMU filter; don't skip because sensor is quiet
            q_f_new = self.madgwickFingers[i].updateIMU(self.fingerQuats_WorldFrame[i], g, a)
            q_f_new = q_f_new / np.linalg.norm(q_f_new)
            q_f_new = self._ensure_quat_continuity(q_f_new, f"finger{i}")
            self.fingerQuats_WorldFrame[i] = q_f_new

        # > After updates, transform to calibrated frame
        self._update_all_quats()

    # * Ensure quaternion sign continuity to avoid sudden flips.
    def _ensure_quat_continuity(self, q_new, key):
        q_prev = self._prev_quat.get(key)
        if q_prev is None:
            self._prev_quat[key] = q_new.copy()
            return q_new
        
        # > Dot product sign check
        if np.dot(q_prev, q_new) < 0:
            q_new = -q_new
        self._prev_quat[key] = q_new.copy()
        return q_new
    
    def update_sample_rate(self, new_rate):
        """Update Madgwick filter frequency dynamically."""
        self.sample_rate = new_rate
        self.madgwickPalm.frequency = new_rate
        for f in self.madgwickFingers:
            f.frequency = new_rate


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
            
            q_new = new_rot.as_quat()
            q_new /= np.linalg.norm(q_new)

            self.palmQuat_CalibratedFrame = q_new
            self.palmQuat_CalibratedFrame_RotObj = new_rot
            self.palmQuat_CalibratedFrame_RotObj_inv = new_rot.inv()
        
        else:
            self.palmQuat_CalibratedFrame = self.palmQuat_WorldFrame.copy()
            self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame)
            self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()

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

        # for i in range(5):
        #     finger_rot_world = R.from_quat(self.fingerQuats_WorldFrame[i])
            
        #     if self.calibrated:
        #         # > Current palm and finger in world frame
        #         palm_rot_world = R.from_quat(self.palmQuat_WorldFrame)
                
        #         # > Calibrated palm and finger orientations (recorded at calibration time)
        #         palm_rot_calib = R.from_quat(self.palmQuat_Calibrated)
        #         finger_rot_calib = R.from_quat(self.fingerQuats_Calibrated[i])
                
        #         # > Transform current finger orientation into calibrated palm frame
        #         # > Step 1: express current finger orientation relative to current palm
        #         finger_rel_to_palm = palm_rot_world.inv() * finger_rot_world
                
        #         # > Step 2: express that relative rotation in the *calibrated* palm frame
        #         new_rot = palm_rot_calib * finger_rel_to_palm * finger_rot_calib.inv()
                
        #         # > Save updated quaternions
        #         self.fingerQuats_CalibratedFrame[i] = new_rot.as_quat()
        #         self.fingerQuats_CalibratedFrame_RotObj[i] = new_rot
        #         self.fingerQuats_CalibratedFrame_RotObj_inv[i] = new_rot.inv()
        #     else:
        #         # > Before calibration, just copy world-frame quats
        #         self.fingerQuats_CalibratedFrame[i] = self.fingerQuats_WorldFrame[i].copy()

        """Update finger quaternions relative to the calibrated palm frame,
        removing per-finger zero offsets recorded during calibration."""
        palm_ref_inv = self.palmQuat_Calibrated_RotObj_inv if self.calibrated else None

        for i in range(5):
            finger_rot_world = R.from_quat(self.fingerQuats_WorldFrame[i])

            if self.calibrated:
                # > Transform finger from world → calibrated palm frame
                corrected_rot = palm_ref_inv * self.fingerOffsets[self.FINGER_NAMES[i]]
                new_rot = palm_ref_inv * finger_rot_world

                # > Remove per-finger calibration offset (zero pose)
                new_rot = new_rot * self.fingerQuats_Calibrated_RotObj_inv[i]

                # > Normalize quaternion to prevent drift accumulation
                q_new = new_rot.as_quat()
                q_new /= np.linalg.norm(q_new)

                # > Save updated orientation
                self.fingerQuats_CalibratedFrame[i] = q_new
                self.fingerQuats_CalibratedFrame_RotObj[i] = new_rot
                self.fingerQuats_CalibratedFrame_RotObj_inv[i] = new_rot.inv()

            else:
                # > Uncalibrated mode — just copy raw world orientation
                q = self.fingerQuats_WorldFrame[i]
                self.fingerQuats_CalibratedFrame[i] = q.copy()
                rot = R.from_quat(q)
                self.fingerQuats_CalibratedFrame_RotObj[i] = rot
                self.fingerQuats_CalibratedFrame_RotObj_inv[i] = rot.inv()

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
            eulers[0] = self.palmQuat_CalibratedFrame_RotObj.as_euler('xyz', degrees=True) # yaw, pitch, roll

            for i in range(5):
                rel_rot = self.palmQuat_CalibratedFrame_RotObj.inv() * self.fingerQuats_CalibratedFrame_RotObj[i]
                eulers[i + 1] = rel_rot.as_euler('xyz', degrees=True)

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
        joint_angles[40] = np.clip(np.radians(palm_pitch) * 0.3, -1, 1)   # wrist flexion

        for i, fname in enumerate(self.FINGER_NAMES):
            _, pitch, _ = euler_angles[i + 1]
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
                # -----------------------------
                # Use splay/fist calibrated positions
                # -----------------------------
                splay_pitch = np.radians(self.SplayPosEuler[i + 1][2])
                fist_pitch = np.radians(self.FistPosEuler[i + 1][2])

                if fist_pitch != splay_pitch:
                    curl = np.clip((pitch_rad - splay_pitch) / (fist_pitch - splay_pitch), 0, 1)
                else:
                    curl = 0

                joint_angles[joints[0]] = curl * ranges[0]
                joint_angles[joints[1]] = curl * ranges[1]
                joint_angles[joints[2]] = curl * ranges[2]

        # ------------------------
        # Temporal smoothing step
        # ------------------------
        if not hasattr(self, 'prev_joint_angles'):
            self.prev_joint_angles = joint_angles.copy()
        else:
            for j in joint_angles:
                joint_angles[j] = 0.3 * joint_angles[j] + 0.7 * self.prev_joint_angles.get(j, joint_angles[j])
            self.prev_joint_angles = joint_angles.copy()

        
        # > Return only the requested finger, or palm if None
        # finger = "F1"  # Pinkie
        finger = "F2"  # Ring
        # finger = "F3"  # Middle
        # finger = "F4"  # Index
        # finger = "F5"  # Thumb
        # finger = None  # Palm

        if finger is None:
            # > Return only the palm
            return {39: joint_angles[39], 40: joint_angles[40]}
        elif finger in self.FINGER_NAMES:
            # > Return both palm + selected finger
            finger_joints = self.finger_joint_mapping[finger]
            result = {39: joint_angles[39], 40: joint_angles[40]}  # include palm
            result.update({k: joint_angles[k] for k in finger_joints})
            return result
        else:
            raise ValueError(f"Unknown finger '{finger}'. Choose from {self.FINGER_NAMES}.")

        # return joint_angles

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

    def compute_joint_angles_pybullet(self, frame):
        """
        Compute right-hand joint angles (radians) for PyBullet using IMU quaternions.
        Uses robust geometric method: rotation about axis is measured from planar projections,
        not by dot-product of rotvecs.
        """

        self._process_packet(frame)
        joint_angles = {}

        # --------------------------
        # WRIST JOINTS
        # --------------------------
        palm_rot_world = R.from_quat(self.palmQuat_WorldFrame)
        palm_rel_rot = self.palmQuat_Calibrated_RotObj.inv() * palm_rot_world

        wrist_axes = {
            "right_wrist_rotation": np.array([-0.005484, 0.999815, -0.018455]),
            "right_wrist_flexion": np.array([-0.001675, 0.005454, -0.999984])
        }

        # Helper for computing angle about a known axis using plane-projection method
        def compute_angle_about_axis(rot: R, axis: np.ndarray) -> float:
            axis = axis / np.linalg.norm(axis)
            # choose reference vector not parallel to axis
            ref = np.array([1.0, 0.0, 0.0])
            if abs(np.dot(ref, axis)) > 0.9:
                ref = np.array([0.0, 1.0, 0.0])
            v1 = ref - np.dot(ref, axis) * axis
            v1 /= np.linalg.norm(v1)
            v2 = rot.apply(ref)
            v2 -= np.dot(v2, axis) * axis
            v2 /= np.linalg.norm(v2)
            angle = np.arctan2(np.dot(np.cross(v1, v2), axis), np.dot(v1, v2))
            return angle

        for joint_name, axis in wrist_axes.items():
            angle = compute_angle_about_axis(palm_rel_rot, axis) * self.wrist_scale
            joint_index = [k for k, v in self.right_hand_joints.items() if v == joint_name][0]
            joint_angles[joint_index] = np.clip(angle, -1.0, 1.0)

        # --------------------------
        # FINGER JOINTS
        # --------------------------
        urdf_axes = {
            "F5": [np.array([-0.005484,0.999815,-0.018455]), np.array([0.1498,0.508524,-0.847916]), np.array([-0.866527,0.483381,0.12439])],
            "F4": [np.array([-0.166062,-0.178987,-0.969735]), np.array([-0.004854,0.178987,-0.983839]), np.array([-0.004854,0.178987,-0.983839])],
            "F3": [np.array([-0.032554,-0.040344,-0.998655]), np.array([-0.002318,0.040344,-0.999183]), np.array([-0.002318,0.040344,-0.999183])],
            "F2": [np.array([-0.069994,-0.064303,-0.995472]), np.array([-0.000383,-0.064303,-0.99793]), np.array([-0.000383,-0.064303,-0.99793])],
            "F1": [np.array([-0.16964,-0.168245,-0.971039]), np.array([0.001556,-0.168245,-0.985744]), np.array([0.001556,-0.168245,-0.985744])]
        }

        for i, finger_id in enumerate(self.FINGER_NAMES):
            finger_rot_world = R.from_quat(self.fingerQuats_WorldFrame[i])

            # quaternion sign continuity
            prev_quat = self._prev_quat[f"finger{i}"]
            if np.dot(finger_rot_world.as_quat(), prev_quat) < 0:
                finger_rot_world = R.from_quat(-finger_rot_world.as_quat())
            self._prev_quat[f"finger{i}"] = finger_rot_world.as_quat()

            # relative rotation to calibrated palm
            finger_rel_rot = self.palmQuat_Calibrated_RotObj.inv() * finger_rot_world

            urdf_joint_indices = self.finger_joint_mapping[finger_id]
            axes = urdf_axes[finger_id]

            for j, joint_index in enumerate(urdf_joint_indices):
                axis = axes[j]
                angle = compute_angle_about_axis(finger_rel_rot, axis) * self.finger_scale
                lower, upper = 0.0, self.joint_ranges[finger_id][j]
                joint_angles[joint_index] = np.clip(angle, lower, upper)

        self.jointangles = joint_angles
        return joint_angles

    # def compute_joint_angles_pybullet(self, frame):
    #     """
    #     Compute the right-hand joint angles in radians, ready for PyBullet,
    #     using the current IMU quaternions, calibrated frame, and URDF axes.
    #     Handles quaternion sign flips and clips to URDF limits.

    #     Returns:
    #         dict: {joint_index: angle_in_radians}
    #     """
    #     self._process_packet(frame)
    #     joint_angles = {}

    #     # --------------------------
    #     # WRIST JOINTS
    #     # --------------------------
    #     palm_rot_world = R.from_quat(self.palmQuat_WorldFrame)
    #     palm_rel_rot = self.palmQuat_Calibrated_RotObj.inv() * palm_rot_world

    #     wrist_axes = {
    #         "right_wrist_rotation": np.array([-0.005484, 0.999815, -0.018455]),
    #         "right_wrist_flexion": np.array([-0.001675, 0.005454, -0.999984])
    #     }

    #     rotvec = palm_rel_rot.as_rotvec()
    #     for joint_name, axis in wrist_axes.items():
    #         angle = np.dot(rotvec, axis) * self.wrist_scale

    #         # get joint index from the mapping
    #         joint_index = [k for k, v in self.right_hand_joints.items() if v == joint_name][0]

    #         # simple clipping to avoid exceeding limits
    #         lower, upper = -1.0, 1.0
    #         joint_angles[joint_index] = np.clip(angle, lower, upper)

    #     # --------------------------
    #     # FINGER JOINTS
    #     # --------------------------
    #     urdf_axes = {
    #         "F5": [np.array([-0.005484,0.999815,-0.018455]), np.array([0.1498,0.508524,-0.847916]), np.array([-0.866527,0.483381,0.12439])],  # Thumb
    #         "F4": [np.array([-0.166062,-0.178987,-0.969735]), np.array([-0.004854,0.178987,-0.983839]), np.array([-0.004854,0.178987,-0.983839])],  # Index
    #         "F3": [np.array([-0.032554,-0.040344,-0.998655]), np.array([-0.002318,0.040344,-0.999183]), np.array([-0.002318,0.040344,-0.999183])],  # Middle
    #         "F2": [np.array([-0.069994,-0.064303,-0.995472]), np.array([-0.000383,-0.064303,-0.99793]), np.array([-0.000383,-0.064303,-0.99793])],  # Ring
    #         "F1": [np.array([-0.16964,-0.168245,-0.971039]), np.array([0.001556,-0.168245,-0.985744]), np.array([0.001556,-0.168245,-0.985744])]  # Pinkie
    #     }

    #     for i, finger_id in enumerate(self.FINGER_NAMES):
    #         finger_rot_world = R.from_quat(self.fingerQuats_WorldFrame[i])

    #         # Ensure quaternion sign continuity
    #         prev_quat = self._prev_quat[f"finger{i}"]
    #         if np.dot(finger_rot_world.as_quat(), prev_quat) < 0:
    #             finger_rot_world = R.from_quat(-finger_rot_world.as_quat())
    #         self._prev_quat[f"finger{i}"] = finger_rot_world.as_quat()

    #         # Rotation relative to calibrated palm
    #         finger_rel_rot = self.palmQuat_Calibrated_RotObj.inv() * finger_rot_world

    #         urdf_joint_indices = self.finger_joint_mapping[finger_id]
    #         axes = urdf_axes[finger_id]

    #         for j, joint_index in enumerate(urdf_joint_indices):
    #             axis = axes[j]
    #             angle = np.dot(finger_rel_rot.as_rotvec(), axis) * self.finger_scale

    #             lower = 0.0
    #             upper = self.joint_ranges[finger_id][j]
    #             joint_angles[joint_index] = np.clip(angle, lower, upper)

    #             self.jointangles = joint_angles

    #     return joint_angles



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
    
    def printPos(self):
        
        if not self.calibrated:
            print("Hand not calibrated.")
            return

        print("===============================================================")
        print(f"Print Counter: {self.printcounter}")
        print("\nCurrent Position Euler Angles:")
        for i, name in enumerate(["Palm"] + self.FINGER_NAMES):
            print(f"{name}: {self.euler[i]}")

        print("\nCurrent Position Quats (World frame):")
        print(f"Palm: {self.palmQuat_WorldFrame}")
        for i, name in enumerate(self.FINGER_NAMES):    
            print(f"{name}: {self.fingerQuats_WorldFrame[i]}")

        print("\nCurrent Position Quats (Calibrated frame):")
        print(f"Palm: {self.palmQuat_CalibratedFrame}")
        for i, name in enumerate(self.FINGER_NAMES):    
            print(f"{name}: {self.fingerQuats_CalibratedFrame[i]}")

        self.printcounter += 1


