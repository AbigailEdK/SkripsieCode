from ahrs.filters import Madgwick
import numpy as np
from scipy.spatial.transform import Rotation as R


class Hand:
    FINGER_NAMES = ["F1", "F2", "F3", "F4", "F5"]
    FINGER_TO_NAME = {"F1":"pinkie", "F2":"ring", "F3":"middle", "F4":"index", "F5":"thumb"}

    def __init__(self, sample_rate):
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
            "F4": [41, 42, 43],  # index - proximal, intermediate, distal
            "F3": [44, 45, 46],  # middle - proximal, intermediate, distal
            "F2": [47, 48, 49],  # ring - proximal, intermediate, distal
            "F1": [50, 51, 52]   # pinky - proximal, intermediate, distal
        }

        # Joint movement ranges (radians)
        self.joint_ranges = {
            "F5": [1.0, 1.2, 0.8],   # thumb rotation, proximal, distal
            "F4": [1.5, 1.0, 0.6],   # index proximal, intermediate, distal
            "F3": [1.5, 1.0, 0.6],   # middle proximal, intermediate, distal
            "F2": [1.5, 1.0, 0.6],   # ring proximal, intermediate, distal
            "F1": [1.2, 0.8, 0.5]    # pinky proximal, intermediate, distal
        }

        # Scaling factors for orientation to joint angle conversion
        self.wrist_scale = 0.015
        self.finger_scale = 0.01

        self.euler = [None]*6  # Euler angles (roll, pitch, yaw) for palm + 5 fingers
        
        # # FIX: Initialize quaternions as float arrays, not integer arrays
        # self.madgwickFingers = [None]*5
        self.quats = [np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64) for _ in range(6)]  # FIX: Use float64

        # Calibration data structures
        self.SplayPosEuler = [None]*6  # Splayed position (max) for palm + 5 fingers
        self.FistPosEuler = [None]*6   # Fist position (min) for palm + 5 fingers
        self.calibrated = False

        # # Initialize Madgwick filters for all six entities
        # self.madgwickPalm = Madgwick(frequency=sample_rate)

        # for i in range(5):
        #     self.madgwickFingers[i] = Madgwick(frequency=sample_rate)
        #     # Quaternions already initialized above as float64

        # FIX: Use float64 for palm quaternion
        # self.palmQuat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)

        self.palmRot = R.from_quat(self.quats[0])
        self.fingerRots = [R.from_quat(q) for q in self.quats[1:]]

    def _splaySet(self, splaySamples):
        """Calibrate splay position (maximum extension)"""
        samples_array = np.array(splaySamples)
        averaged = np.mean(samples_array, axis=0)

        self._processPacket(averaged)
        self._madgToEuler()
        self.SplayPosEuler = self.euler.copy()
        
    def _fistSet(self, fistSamples):
        """Calibrate fist position (maximum flexion)"""
        samples_array = np.array(fistSamples)
        averaged = np.mean(samples_array, axis=0)

        self._processPacket(averaged)
        self._madgToEuler()
        self.FistPosEuler = self.euler.copy()

    def calibrate(self, splaySamples, fistSamples):
        """Calibrate hand using splay and fist positions"""
        self._splaySet(splaySamples)
        self._fistSet(fistSamples)
        self.calibrated = True
        print("Hand calibration complete")
        
    # def _palmMadgwick(self, palmRaw):
    #     """Apply Madgwick filter to palm data - FIXED VERSION"""
    #     acc = palmRaw[0:3]    # ax, ay, az
    #     gyr = palmRaw[3:6]    # gx, gy, gz
    #     mag = palmRaw[6:9]    # mx, my, mz

    #     if not self.calibrated:
    #         self.palmQuat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    #     else:
    #         # Use IMU mode (no magnetometer) to avoid magnetic interference issues
    #         self.palmQuat = self.madgwickPalm.updateMARG(self.palmQuat, gyr, acc, mag)

    # def _fingerMadgwick(self, fingersRaw):
    #     """Apply Madgwick filter to finger data - FIXED VERSION"""
    #     fingersRaw = np.array(fingersRaw)  # shape (5,6)
    #     accs = fingersRaw[:, 0:3]
    #     gyros = fingersRaw[:, 3:6]

    #     # FIX: Always update finger Madgwick, not just when calibrated
    #     for i in range(5):
    #         self.fingerQuats[i] = self.madgwickFingers[i].updateIMU(
    #             self.fingerQuats[i], gyros[i], accs[i]
    #         )
        
    #     # Only apply relative transformation when calibrated
    #     if self.calibrated:
    #         self._updateFingersRelative()

    def _updateFingersRelative(self):
        """Update finger quaternions relative to palm - FIXED VERSION"""
        # Don't update the Rotation objects here - keep them as absolute orientations
        # The relative transformation should only be applied when needed for Euler conversion
        
        # Just update the quaternions, keep Rotation objects as absolute
        self.palmRot = R.from_quat(self.quats[0])
        
        for i in range(5):
            self.fingerRots[i] = R.from_quat(self.quats[i+1])

    def _madgToEuler(self):
        """Convert to Euler angles with proper relative transformation - FIXED VERSION"""
        try:
            # Update palm rotation
            self.palmRot = R.from_quat(self.quats[0])
            
            # Get palm Euler angles (absolute)
            self.euler[0] = self.palmRot.as_euler('ZYX', degrees=True)
            
            # For fingers, calculate relative to palm
            palm_inv = self.palmRot.inv()
            
            for i in range(5):
                # Update finger rotation (absolute)
                self.fingerRots[i] = R.from_quat(self.quats[i+1])
                
                # Calculate relative rotation for Euler conversion
                relative_rot = palm_inv * self.fingerRots[i]
                self.euler[i+1] = relative_rot.as_euler('ZYX', degrees=True)
                
            # DEBUG: Print actual Euler values
            # print(f"ACTUAL EULER - Palm: {self.euler[0]}, F1: {self.euler[1]}")
            
        except Exception as e:
            print(f"Error in Euler conversion: {e}")
            # Fallback
            self.euler[0] = [0, 0, 0]
            for i in range(5):
                self.euler[i+1] = [0, 0, 0]

    def _stripPacket(self, packet_str):
        """Strip incoming data packets"""
        s = packet_str.strip().rstrip('*').strip()
        parts = [p.strip() for p in s.split(',') if p.strip() != ""]
        vals = [float(p) for p in parts]
        return vals

    def _unwrapPacket(self, vals):
        """Unwrap incoming data packets into palm and finger data"""
        self.quats[0] = np.array(vals[0:4])     # Palm: [w1, q1, q2, q3]
        self.quats[1] = np.array(vals[4:8])     # F1:   [w1, q1, q2, q3]
        self.quats[2] = np.array(vals[8:12])    # F2:   [w1, q1, q2, q3]
        self.quats[3] = np.array(vals[12:16])   # F3:   [w1, q1, q2, q3]
        self.quats[4] = np.array(vals[16:20])   # F4:   [w1, q1, q2, q3]
        self.quats[5] = np.array(vals[20:24])   # F5:   [w1, q1, q2, q3]
        # return P, np.array([F1, F2, F3, F4, F5])
    
    def _processPacket(self, frame):
        """Process incoming data packets with validation"""
        try:
            # print(f"RAW FRAME LENGTH: {len(frame)}")  # DEBUG
            # print(f"RAW FRAME FIRST 10: {frame[:10]}")  # DEBUG
            
            self._unwrapPacket(frame)
            
            # DEBUG: Print raw sensor values
            # print(f"PALM ACC: {P[0:3]} GYR: {P[3:6]}") 
            # print(f"F1 ACC: {fingers[0][0:3]} GYR: {fingers[0][3:6]}")
            
            # Validate data isn't all zeros or NaN
            if np.any(np.isnan(self.quats[0])) or np.all(self.quats[0] == 0):
                print("WARNING: Invalid palm data")
                return
                

            if self.calibrated:
                self._updateFingersRelative()
            
            # DEBUG: Print quaternions after update
            # print(f"Palm Quat: {self.palmQuat}")
            # print(f"F1 Quat: {self.fingerQuats[0]}")
            # print(f"F2 Quat: {self.fingerQuats[1]}")
            # print(f"F3 Quat: {self.fingerQuats[2]}")
            # print(f"F4 Quat: {self.fingerQuats[3]}")
            # print(f"F5 Quat: {self.fingerQuats[4]}")

        except Exception as e:
            print(f"Error processing packet: {e}")

    def normalized_finger_angles(self, euler_angles):
        """
        Use calibration data to normalize finger angles between fist (0) and splay (1) positions
        Focuses on pitch component for flexion/extension
        """
        normalized = []
        
        for i in range(6):  # palm + 5 fingers
            if self.SplayPosEuler[i] is None or self.FistPosEuler[i] is None:
                normalized.append(0.5)  # Default middle position
                continue
                
            current = np.array(euler_angles[i])
            splay = np.array(self.SplayPosEuler[i])
            fist = np.array(self.FistPosEuler[i])
            
            # Normalize pitch component (typically flexion/extension)
            # Ensure we don't divide by zero
            pitch_range = splay[1] - fist[1]
            if abs(pitch_range) > 1e-6:  # Avoid division by zero
                norm_pitch = (current[1] - fist[1]) / pitch_range
            else:
                norm_pitch = 0.5  # Default middle position
                
            normalized.append(np.clip(norm_pitch, 0.0, 1.0))
    
        return normalized

    def updateHand(self, frame):
        """
        Update hand state with new frame - DEBUG VERSION
        """
        self._processPacket(frame)
        self._madgToEuler()
        
        # DEBUG: Check if Rotation objects have valid data
        # print(f"Palm Rotation as matrix: {self.palmRot.as_matrix()}")
        # print(f"F1 Rotation as matrix: {self.fingerRots[0].as_matrix()}")
        
        return self.euler
    
    def frame_to_joint_angles(self, frame):
        """
        Convert sensor orientations to URDF joint angles - FINAL WORKING VERSION
        """
        # Update hand state and get current Euler angles
        euler_angles = self.updateHand(frame)
        
        joint_angles = {}
        
        # Wrist joints from palm orientation
        # Use roll for wrist rotation, pitch for wrist flexion
        palm_roll, palm_pitch, palm_yaw = euler_angles[0]
        joint_angles[39] = np.clip(np.radians(palm_roll) * 0.5, -1.0, 1.0)   # wrist_rotation
        joint_angles[40] = np.clip(np.radians(palm_pitch) * 0.3, -1.0, 1.0)  # wrist_flexion
        
        # Finger joints - map pitch to flexion (most important for grasping)
        for i, finger_name in enumerate(self.FINGER_NAMES):
            finger_roll, finger_pitch, finger_yaw = euler_angles[i+1]
            
            joints = self.finger_joint_mapping[finger_name]
            ranges = self.joint_ranges[finger_name]
            
            # Convert pitch to radians and normalize for flexion
            # Positive pitch typically means finger extension, negative means flexion
            pitch_rad = np.radians(finger_pitch)
            
            # Map pitch to joint angles (adjust these values based on your sensor orientation)
            if finger_name == "F5":  # Thumb - different mapping
                # Thumb uses different joints: rotation, proximal, distal
                joint_angles[joints[0]] = np.clip(pitch_rad * 0.5, -1.0, 1.0)   # rotation
                joint_angles[joints[1]] = np.clip(-pitch_rad * 2.0, 0, ranges[1])  # proximal
                joint_angles[joints[2]] = np.clip(-pitch_rad * 1.5, 0, ranges[2])  # distal
            else:  # Other fingers
                # Progressive flexion: proximal > intermediate > distal
                flexion = np.clip(-pitch_rad * 2.0, 0, 1.0)  # Negative pitch for flexion
                
                joint_angles[joints[0]] = flexion * ranges[0]  # proximal
                joint_angles[joints[1]] = flexion * ranges[1]  # intermediate  
                joint_angles[joints[2]] = flexion * ranges[2]  # distal
        
        return joint_angles

    def _fallback_joint_mapping(self, euler_angles):
        """
        Fallback mapping when calibration is not available
        Uses direct Euler angle to joint conversion
        """
        joint_angles = {}
        
        # Wrist joints
        palm_roll, palm_pitch, palm_yaw = euler_angles[0]
        joint_angles[39] = np.clip(palm_roll * self.wrist_scale * 0.5, -1.0, 1.0)
        joint_angles[40] = np.clip(palm_pitch * self.wrist_scale * 0.5, -1.0, 1.0)
        
        # Finger joints - simple pitch mapping
        for i, finger_name in enumerate(self.FINGER_NAMES):
            finger_euler = euler_angles[i+1]
            pitch = finger_euler[1]  # Use pitch component for flexion
            
            joints = self.finger_joint_mapping[finger_name]
            ranges = self.joint_ranges[finger_name]
            
            # Simple normalized pitch mapping (assuming ±90 degree range)
            norm_pitch = np.clip(pitch / 90.0, 0.0, 1.0)
            
            joint_angles[joints[0]] = norm_pitch * ranges[0] * 0.5
            joint_angles[joints[1]] = norm_pitch * ranges[1] * 0.5
            joint_angles[joints[2]] = norm_pitch * ranges[2] * 0.5
        
        return joint_angles

    def getEuler(self):
        """Get current Euler angles"""
        return {
            "Palm": self.euler[0],
            "Fingers": {
                "F1": self.euler[1],
                "F2": self.euler[2],
                "F3": self.euler[3],
                "F4": self.euler[4],
                "F5": self.euler[5]
            } 
        }  
    
    def getQuats(self):
        """Get current quaternions"""           
        return {
            "Palm": self.quats[0],
            "Fingers": {
                "F1": self.quats[1],
                "F2": self.quats[2],
                "F3": self.quats[3],
                "F4": self.quats[4],
                "F5": self.quats[5],
            } 
        }

    def get_calibration_status(self):
        """Return calibration status and ranges"""
        if not self.calibrated:
            return "Not calibrated"
        
        status = "Calibration Ranges:\n"
        for i in range(6):
            name = "Palm" if i == 0 else f"F{i}"
            splay = self.SplayPosEuler[i]
            fist = self.FistPosEuler[i]
            range_vals = np.array(splay) - np.array(fist)
            status += f"{name}: Pitch range = {range_vals[1]:.2f} degrees\n"
            
        return status