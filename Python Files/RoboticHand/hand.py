from ahrs.filters import Madgwick
import numpy as np
from scipy.spatial.transform import Rotation as R


class Hand:
    FINGER_NAMES = ["F1", "F2", "F3", "F4", "F5"]
    FINGER_TO_NAME = {"F1":"thumb", "F2":"index", "F3":"middle", "F4":"ring", "F5":"pinky"}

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

        self.euler = [None]*6 # Euler angles (roll, pitch, yaw) for palm + 5 fingers
        
        self.madgwickFingers = [None]*5
        self.fingerQuats = [None]*5

        # ----- Initialise calibration data structures -----
        self.SplayPosEuler = [None]*6 # Splayed position (max) for palm + 5 fingers
        self.FistPosEuler = [None]*6  # Fist position (min) for palm + 5 fingers
        self.calibrated = False

        # ----- Initialise Madgwick filters for all six entities -----
        self.madgwickPalm = Madgwick(frequency=sample_rate)  # Initialize filter

        for i in range(5):
            self.madgwickFingers[i] = Madgwick(frequency=sample_rate)  # Initialize filter
            self.fingerQuats[i] = np.array([1, 0, 0, 0]) # Identity quaternion to start

        self.palmQuat = np.array([1, 0, 0, 0])

    def _splaySet(self, splaySamples): # Calibrate splay position 
        # Receive splayed position values for each finger, 100 times
        # Set them as the maximum position values

        samples_array = np.array(splaySamples)
        averaged = np.mean(samples_array, axis=0)

        self._processPacket(averaged)
        self._madgToEuler()
        self.SplayPosEuler = self.euler
        
    def _fistSet(self, fistSamples): # Calibrate fist position
        # Record closed fist position values for each finger
        # Set them as the minimum position values

        samples_array = np.array(fistSamples)
        averaged = np.mean(samples_array, axis=0)

        self._processPacket(averaged)
        self._madgToEuler()
        self.FistPosEuler = self.euler

    def calibrate(self, splaySamples, fistSamples): # Calibrate hand
        # Call fistSet() and splaySet() to set min and max positions
        # Mark the hand as calibrated

        self._splaySet(splaySamples)
        self._fistSet(fistSamples)

        self.calibrated = True
        
    def _palmMadgwick(self, palmRaw): # Apply Madgwick filter to palm data
        # Apply Madgwick filter to palm data
        # Use palm orientation as reference frame for fingers

        # Split P into acc, gyr, mag
        acc = palmRaw[0:3]    # ax, ay, az
        gyr = palmRaw[3:6]    # gx, gy, gz
        mag = palmRaw[6:9]    # mx, my, mz

        if self.calibrated == False:
            self.palmQuat = np.array([1, 0, 0, 0]) # Identity quaternion if not calibrated

        else:
            self.palmQuat = self.madgwickPalm.updateMARG(self.palmQuat, gyr, acc, mag) #set palm quaternion from Madgwick filter


    def _fingerMadgwick(self, fingersRaw): # Apply Madgwick filter to finger data
        # Apply Madgwick filter to each finger's data
        # Store resulting quaternions for each finger
        # Use palm as reference frame to calculate relative orientation of each finger

        if self.calibrated == False:
            pass
        
        else:
            for i in range(5):
                acc = fingersRaw[i][0:3]
                gyr = fingersRaw[i][3:6]
                self.fingerQuats[i] = self.madgwickFingers[i].updateIMU(self.fingerQuats[i], gyr, acc)

            self._updateFingersRelative()

    def _updateFingersRelative(self): # Update finger quaternions relative to palm
        # Calculate each finger's orientation relative to the palm's orientation
        # Store relative quaternions for each finger

        rPalm = R.from_quat(self.palmQuat)       # Convert palm quaternion to Rotation object
        rPalm_inv = rPalm.inv()                  # Invert palm rotation to get reference frame

        rFinger = [None]*5

        for i in range(5):
            rFinger[i] = R.from_quat(self.fingerQuats[i])  # Convert finger quaternion to Rotation object   
            rFinger_rel = rPalm_inv * rFinger[i]            # Calculate finger relative to palm
            self.fingerQuats[i] = rFinger_rel.as_quat()     # Store relative finger quaternion

    def _madgToEuler(self): # Convert Madgwick output to Euler angles
        # Convert each finger's quaternion to Euler angles (roll, pitch, yaw)
        # Store Euler angles for each finger
        
        self.euler[0] = R.from_quat(self.palmQuat).as_euler('xyz', degrees=True)

        for i in range(5):
            self.euler[i+1] = R.from_quat(self.fingerQuats[i]).as_euler('xyz', degrees=True)

    def _stripPacket(self, packet_str): # Strip incoming data packets

        s = packet_str.strip().rstrip('*').strip()
        parts = [p.strip() for p in s.split(',') if p.strip() != ""]
        vals = [float(p) for p in parts]

        return vals

    def _unwrapPacket(self, packet_str): # Unwrap incoming data packets
        # Read incoming data packets from serial stream
        # Separate sensor data into individual finger data
        # Store raw sensor data for each finger

        vals = self.stripPacket(packet_str)

        P = np.array(vals[0:9])     # → [ax, ay, az, gx, gy, gz, mx, my, mz]
        F1 = np.array(vals[9:15])   # → [ax, ay, az, gx, gy, gz]
        F2 = np.array(vals[15:21])  # → [ax, ay, az, gx, gy, gz]
        F3 = np.array(vals[21:27])  # → [ax, ay, az, gx, gy, gz]
        F4 = np.array(vals[27:33])  # → [ax, ay, az, gx, gy, gz]
        F5 = np.array(vals[33:39])  # → [ax, ay, az, gx, gy, gz]

        return P, np.array([F1, F2, F3, F4, F5])
    
    def _processPacket(self, packet_str): # Process incoming data packets
        # Call unwrapPacket() to separate sensor data
        # Update raw sensor data for palm and fingers
        # Apply Madgwick filter and convert to Euler angles

        P, fingers = self._unwrapPacket(packet_str)

        self._palmMadgwick(P)
        self._fingerMadgwick(fingers)

    def updateHand(self, packet_str): # Update hand state with new data packet
        # Call processPacket() to update hand state with new data packet
        # Update Euler angles for palm and fingers

        self._processPacket(packet_str)
        self._madgToEuler()

        return self.euler
    
    def getEuler(self): # Get current Euler angles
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
    
    def getQuats(self): # Get current quaternions           
        return {
        "Palm": self.palmQuat,
        "Fingers": {
            "F1": self.fingerQuats[0],
            "F2": self.fingerQuats[1],
            "F3": self.fingerQuats[2],
            "F4": self.fingerQuats[3],
            "F5": self.fingerQuats[4],
        } 
        }

    def frame_to_joint_angles(self, frame):
        """
        Converts 39-value frame into dictionary {joint_index: angle}.
        Assumes frame layout matches your joint order.
        """
        return {joint: frame[i] for i, joint in enumerate(self.right_hand_joints.keys())}
    


