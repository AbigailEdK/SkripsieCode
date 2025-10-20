import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation as R
import matplotlib.pyplot as plt



class Hand:
    """
    Represents a human hand modeled from IMU sensor data using Madgwick filters.
    Handles calibration, orientation tracking, and conversion to joint angles.
    """

    FINGER_NAMES = ["F1", "F2", "F3", "F4", "F5"]
    FINGER_TO_NAME = {"F1": "pinkie", "F2": "ring", "F3": "middle", "F4": "index", "F5": "thumb"}

    def __init__(self, sample_rate: float, debug: bool = True):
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
            "F1": [1.2, 0.8, 0.5], # Pinkie - proximal, inter, distal
            "F2": [1.5, 1.0, 0.6], # Ring - proximal, inter, distal
            "F3": [1.5, 1.0, 0.6], # Middle - proximal, inter, distal   
            "F4": [1.5, 1.0, 0.6], # Index - proximal, inter, distal
            "F5": [1.0, 1.2, 0.8]  # Thumb - rotation, proximal, distal
        }

        # === SCALING ===
        self.wrist_scale = 0.015
        self.finger_scale = 0.01
        self.madgBeta = 0.31  # Madgwick filter gain
        self.madgZeta = 0.01  # Madgwick filter zeta

        # === FILTERS ===
        self.madgwickPalm = Madgwick(beta=self.madgBeta, frequency=sample_rate, zeta=self.madgZeta)
        self.madgwickFingers = [Madgwick(beta=self.madgBeta, frequency=sample_rate, zeta=self.madgZeta) for _ in range(5)]

        # === STATE VARIABLES ===
        self.euler = [np.zeros(3)] * 6

        # > Anchor quaternions from calibration (Does not change after calibration)
        self.palmQuat_Calibrated = np.array([1, 0, 0, 0], dtype=np.float64)
        self.palmQuat_Calibrated_RotObj = R.from_quat(self.palmQuat_Calibrated)
        self.palmQuat_Calibrated_RotObj_inv = self.palmQuat_Calibrated_RotObj.inv()

        self.fingerQuats_Calibrated = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_Calibrated_RotObj = [R.from_quat(q) for q in self.fingerQuats_Calibrated]
        self.fingerQuats_Calibrated_RotObj_inv = [r.inv() for r in self.fingerQuats_Calibrated_RotObj]

        self.fingerQuats_Calibrated_Fist = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_Calibrated_Fist_RotObj = [R.from_quat(q) for q in self.fingerQuats_Calibrated_Fist]
        self.fingerQuats_Calibrated_Fist_RotObj_inv = [r.inv() for r in self.fingerQuats_Calibrated_Fist_RotObj]

        # > Current incoming palm quaternion
        self.palmQuat_WorldFrame = np.array([1, 0, 0, 0], dtype=np.float64)

        # > Updated current palm quaternion into calibrated frame
        self.palmQuat_CalibratedFrame = np.array([1, 0, 0, 0], dtype=np.float64)
        self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame)
        self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()

        # > Current incoming finger quaternions
        self.fingerQuats_WorldFrame = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        
        # > Updated current finger quaternions into calibrated frame
        self.fingerQuats_CalibratedFrame = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_CalibratedFrame_RotObj = [R.from_quat(q) for q in self.fingerQuats_CalibratedFrame]
        self.fingerQuats_CalibratedFrame_RotObj_inv = [r.inv() for r in self.fingerQuats_CalibratedFrame_RotObj]    
        
        # === CALIBRATION ===
        self.SplayPosEuler = [None] * 6
        self.FistPosEuler = [None] * 6
        self.calibrated = False
        self.firstRun = True

        # > Palm axis calibration variables
        self.palmQuatSplay_WorldFrame = np.array([1, 0, 0, 0], dtype=np.float64)
        self.palmQuatRoll_WorldFrame = np.array([1, 0, 0, 0], dtype=np.float64)
        self.palmQuatFlex_WorldFrame = np.array([1, 0, 0, 0], dtype=np.float64)
        self.palmQuat_Fist = np.array([1, 0, 0, 0], dtype=np.float64)

        # > Finger axis calibration variables
        self.fingerQuats_Splay = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_Fist = [np.array([1, 0, 0, 0], dtype=np.float64) for _ in range(5)]
        
        # todo Add third calibration routine just for thumb movements
        self.fingerQuats_Thumb_Splay= np.array([1, 0, 0, 0], dtype=np.float64)
        self.fingerQuats_Thumb_Rotated = np.array([1, 0, 0, 0], dtype=np.float64)

        self.finger_twist_axes = np.array([None] * 5)  # axis of rotation for each finger in world frame
        self.RollAxis = np.array([0, 0, 0], dtype=np.float64)  # axis of rotation for palm roll in world frame
        self.FlexAxis = np.array([0, 0, 0], dtype=np.float64)  # axis of rotation for palm flex in world frame
        self.finger_max_angles = np.array([0] * 5)    # maximum rotation angle for each finger in radians

    def _reset_filters(self):
        """Reset all Madgwick filters to identity quaternion."""
        # if not self.calibrated:
        #     self.madgBeta = 0.1
        #     self.madgZeta = 0.01
        # else:
        #     self.madgBeta = 0.033
        #     self.madgZeta = 0.003
        
        # Reset palm filter
        self.madgwickPalm = Madgwick(beta = self.madgBeta, frequency=self.sample_rate, zeta=self.madgZeta)
        self.palmQuat_WorldFrame = np.array([0, 0, 0, 1], dtype=np.float64)  # [x,y,z,w] identity
        
        # Reset finger filters
        self.madgwickFingers = [Madgwick(beta = self.madgBeta, frequency=self.sample_rate, zeta=self.madgZeta) for _ in range(5)]
        self.fingerQuats_WorldFrame = [np.array([0, 0, 0, 1], dtype=np.float64) for _ in range(5)]
        
        # if self.debug:
        #     print("Filters reset to identity")

    def update_sample_rate(self, new_rate):
        """Update the sample rate for all Madgwick filters."""
        self.sample_rate = new_rate
        self.madgwickPalm.frequency = new_rate
        
        for filter in self.madgwickFingers:
            filter.frequency = new_rate

    # -------------------------------------------------------
    # --------------------- CALIBRATION ---------------------
    # -------------------------------------------------------
    # * Calibrate splay and fist positions, with flip correction, to compute max finger angles and twist axes.
    def calibrate(self, splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes):
        # | Get 50 samples of splay and fist positions from calibration routines.
        # | Average these values to get stable reference positions, and accelerometer
        # | data to detect flipped fingers. If the accelerometer data goes from positive
        # | to negative along the dominant axis, the finger has flipped upside down. 

        # | Quaternions of splayed hand position are recorded and later used as a reference
        # | for all other movement. Fist position quaternions are then also updated, and the
        # | accelerometer data is used to detect and correct any flipped fingers. If a finger 
        # | has been flipped, its quaternion is rotated 180° about an axis perpendicular to 
        # | the palm.

        # | After the correction, the relative rotation from splay to fist is computed for each 
        # | finger, and decomposed into twist (about the finger's main axis) and swing (the rest). 
        # | The twist axis is defined as the axis of rotation that aligns the splay position with 
        # | the fist position. The maximum angle of rotation about this axis is stored as the 
        # | finger's maximum flexion angle. These maximum angles are then used to scale future 
        # | movements. 

        # === EXTRACT ACCEL DATA ===
        # > Extract average accelerometer data for palm and fingers for flip detection in fingers and palm
        self.palmAcc_Splay, self.fingerAcc_Splay = self._extract_accel(splaySamples) 
        self.palmAcc_Fist, self.fingerAcc_Fist = self._extract_accel(fistSamples) 
        self.palmAcc_Roll, self.fingerAcc_Roll = self._extract_accel(rollSamples)   
        self.palmAcc_Flex, self.fingerAcc_Flex = self._extract_accel(flexSamples)

        # > Initialise lists to hold roll and flex deltas for each beta value
        roll_axes = []
        flex_axes = []  
        fist_axes = []
        beta_range = np.arange(0.001, 0.9, 0.001)

        # > Compute roll and flex deltas over range of beta values
        for beta in beta_range:
            # roll_delta, flex_delta, fist_delta = self._runCalibrations(splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes, beta, beta, beta)
            # roll_deltas.append(roll_delta)
            # flex_deltas.append(flex_delta)
            # fist_deltas.append(fist_delta)

            roll_axis, flex_axis, fist_axis = self._runCalibrations(splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes, beta, beta, beta)

            roll_axes.append(roll_axis)
            flex_axes.append(flex_axis)
            fist_axes.append(fist_axis)

        # > Find optimal beta that individually minimizes both roll and flex deltas
        optimal_beta_roll, optimal_beta_flex, optimal_beta_fist = self.find_optimal_betas(beta_range, roll_axes, flex_axes, fist_axes)

        # optimal_beta_fist = 0.067
        # optimal_beta_flex = 0.13664
        # optimal_beta_roll = 0.3135


        # > Run filters with optimal beta values to get final calibration data
        roll_axis, flex_axis, fist_axis = self._runCalibrations(splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes, optimal_beta_roll, optimal_beta_flex, optimal_beta_fist)

        if self.debug:
            print("================= Calibration Data =================")
            print("Palm Accel Splay:", np.round(self.palmAcc_Splay, 3))
            print("Palm Accel Fist:", np.round(self.palmAcc_Fist, 3))
            print("Palm Accel Roll:", np.round(self.palmAcc_Roll, 3))
            print("Palm Accel Flex:", np.round(self.palmAcc_Flex, 3))
            print("----------------------------------------------------")

            # for i, fname in enumerate(self.FINGER_NAMES):
            #     print(f"Finger {fname} ({self.FINGER_TO_NAME[fname]}) Accel Splay:", np.round(self.fingerAcc_Splay[i], 3))
            #     print(f"Finger {fname} ({self.FINGER_TO_NAME[fname]}) Accel Fist:", np.round(self.fingerAcc_Fist[i], 3)) 
            
            print("-------------------------SPLAY DATA---------------------------")
            print("Palm splay quaternion:", np.round(self.palmQuatSplay_WorldFrame, 3))
            # print("Finger Quaternions (splay):", [np.round(q, 2) for q in self.fingerQuats_Splay])
            # print("Rotation angle (degrees):", self.SplayAngle)
            print("Rotation axis (world frame):", np.round(self.SplayAxis, 3))
            # print("Dot product with Splay axis:", np.dot(self.SplayAxis, self.SplayAxis))
            
            print("--------------------------FIST DATA--------------------------")
            print("Palm fist quaternion (World Frame):", np.round(self.palmQuatFist_WorldFrame, 3))
            print("Palm fist quaternion (Calibrated Frame):", np.round(self.palmQuatFist_CalibratedFrame, 3))
            # print("Finger Quaternions (fist, corrected):", [np.round(q, 2) for q in self.fingerQuats_Fist])
            # print("Rotation angle (degrees):", self.FistAngle)
            # print("Rotation angle delta (degrees):", 0-self.FistAngle)
            print("Fist rotation axis (calibrated frame):", np.round(self.FistAxis, 3))
            # print("Dot product with Splay axis:", np.dot(self.FistAxis, self.SplayAxis))
            
            print("--------------------------ROLL DATA--------------------------")
            print("Palm roll quaternion (World Frame):", np.round(self.palmQuatRoll_WorldFrame, 3))
            print("Palm roll quaternion (Calibrated Frame):", np.round(self.palmQuatRoll_CalibratedFrame, 3))
            # print("Rotation angle (degrees):", self.RollAngle)
            print("Optimal beta (roll):", optimal_beta_roll)
            # print("Rotation angle delta (degrees):", roll_delta)
            print("Roll rotation axis (calibrated frame):", np.round(self.RollAxis, 3))
            print("Dot product with Splay axis:", np.dot(self.RollAxis, self.SplayAxis))
            # print("Roll, Yaw, Pitch angles (degrees):", R.from_quat(self.palmQuatRoll_CalibratedFrame).as_euler('xyz', degrees=True))
            
            print("--------------------------FLEX DATA--------------------------")
            print("Palm flex quaternion (World Frame):", np.round(self.palmQuatFlex_WorldFrame, 3))
            print("Palm flex quaternion (Calibrated Frame):", np.round(self.palmQuatFlex_CalibratedFrame, 3))
            # print("Rotation angle (degrees):", self.FlexAngle)
            print("Optimal beta (flex):", optimal_beta_flex)
            # print("Rotation angle delta (degrees):", flex_delta)
            print("Flex rotation axis (calibrated frame):", np.round(self.FlexAxis, 3))
            print("Dot product with Splay axis:", np.dot(self.FlexAxis, self.SplayAxis))
            print("Dot product with Roll axis:", np.dot(self.FlexAxis, self.RollAxis))
            # print("Roll, Yaw, Pitch angles (degrees):", R.from_quat(self.palmQuatFlex_CalibratedFrame).as_euler('xyz', degrees=True))
            # print("----------------------------------------------------")
                

            # for i, fname in enumerate(self.FINGER_NAMES):
            #     if flips[i]:
            #         print(f"Finger {fname} ({self.FINGER_TO_NAME[fname]}) flipped during calibration and was corrected.")
            # print("Finger Max Angles (degrees):", np.round(np.degrees(self.finger_max_angles), 2))
            # # print("Finger Twist Axes (world frame):", [np.round(axis, 2) for axis in self.finger_twist_axes])
            # print("----------------------------------------------------")


            # print("Palm Flex Axis (world frame):", np.round(self.FlexAxis, 2))
            # print("Dot product of Roll and Flex axes:", np.dot(self.RollAxis, self.FlexAxis))
            print("=====================================================")

        # self.plot_beta_combined(beta_range, np.abs(roll_deltas), np.abs(flex_deltas), np.abs(fist_deltas), optimal_beta=None, title="Beta Optimization")

        self.plotHandAxes()

        self.calibrated = True

        # === RESET TO START POSITION ===
        self._reset_filters()

    def _runCalibrations(self, splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes, beta_roll, beta_flex, beta_fist):

        self.madgBeta = beta_fist

        # === SPLAYED HAND ===
        # > Record quaternions for splay position in world frame
        self._reset_filters()
        self._processSamples(splaySamples, splayTimes) 
        self.palmQuatSplay_WorldFrame = self.palmQuat_WorldFrame.copy()
        # self.fingerQuats_Splay = [q.copy() for q in self.fingerQuats_WorldFrame]
            
        # # > Define splay position as the anchor for all other movement
        # self._setAnchors()  

        # === FIST HAND ===
        # > Record quaternions for fist position in world frame
        self._reset_filters()
        self._processSamples(fistSamples, fistTimes)
        self.palmQuatFist_WorldFrame = self.palmQuat_WorldFrame.copy()
        self.palmQuatFist_CalibratedFrame = self._makeRelative(self.palmQuatFist_WorldFrame)
        
        # # > Detect and correct flipped fingers using accelerometer data
        # self.fingerQuats_Fist, flips = self.detect_and_correct_flips(
        #     finger_accel_splay=self.fingerAcc_Splay,
        #     finger_accel_fist=self.fingerAcc_Fist,
        #     finger_quats=self.fingerQuats_Fist
        #     )

        # # > Compute full finger angle ranges with flip correction
        # self._finger_ranges_from_calibration()
        self.madgBeta = beta_roll

        # === ROLLED HAND ===
        # > Record quaternions for rolled position in world frame
        self._reset_filters()
        self._processSamples(rollSamples, rollTimes)
        self.palmQuatRoll_WorldFrame = self.palmQuat_WorldFrame.copy()
        self.palmQuatRoll_CalibratedFrame = self._makeRelative(self.palmQuatRoll_WorldFrame)

        self.madgBeta = beta_flex

        # === FLEXED HAND ===
        # > Record quaternions for flexed position in world frame
        self._reset_filters()
        self._processSamples(flexSamples, flexTimes)
        self.palmQuatFlex_WorldFrame = self.palmQuat_WorldFrame.copy()
        self.palmQuatFlex_CalibratedFrame = self._makeRelative(self.palmQuatFlex_WorldFrame)

        # > Compute roll and flex axes and angles
        self._compute_Palm_Axes()

        # # > Determine how far from perpendicular the roll and flex axes are to the splay axis
        # roll_delta = min(abs(self.RollAngle - 90), abs(self.RollAngle + 90))
        # flex_delta = min(abs(self.FlexAngle - 90), abs(self.FlexAngle + 90))
        # fist_delta = abs(self.FistAngle - 0)

        # print(f"Beta Roll: {beta_roll}, Roll Delta: {roll_delta}")
        # print(f"Beta Flex: {beta_flex}, Flex Delta: {flex_delta}")
        # print(f"Beta Fist: {beta_fist}, Fist Delta: {fist_delta}")

        return self.RollAxis, self.FlexAxis, self.FistAxis

    # * Set the current splay position as the anchor for all other movement.
    def _setAnchors(self):
        # | Use the splayed hand position as a reference for all other movement.
        # | Every updated quaternion is compared to these anchor ones to determine how
        # | far they have rotated from the base position.

        # > Set splay position as anchor for calibrated frame
        self.palmQuat_Calibrated = self.palmQuatSplay_WorldFrame.copy()
        self.palmQuat_Calibrated_RotObj = R.from_quat(self.palmQuat_Calibrated)
        self.palmQuat_Calibrated_RotObj_inv = self.palmQuat_Calibrated_RotObj.inv()

        self.fingerQuats_Calibrated_Splay = [q.copy() for q in self.fingerQuats_WorldFrame]
        self.fingerQuats_Calibrated_Splay_RotObj = [R.from_quat(q) for q in self.fingerQuats_Calibrated_Splay]
        self.fingerQuats_Calibrated_Splay_RotObj_inv = [r.inv() for r in self.fingerQuats_Calibrated_Splay_RotObj]

        # if self.debug:
        #     print("-------------------- Anchor Data --------------------")
        #     print("Calibrated Palm Quaternion:", np.round(self.palmQuat_Calibrated, 3))
        #     print("Calibrated Finger Quaternions:", [np.round(q, 2) for q in self.fingerQuats_Calibrated_Splay])
        #     print("-----------------------------------------------------")

    # * Convert a world frame quaternion to the calibrated frame.
    def _makeRelative(self, q_curr):
        rot_current = R.from_quat(q_curr)
        rot_new = self.palmQuat_Calibrated_RotObj_inv * rot_current 
        return rot_new.as_quat()
    
    # * Process calibration samples with their corresponding timestamps.
    def _processSamples(self, samples, timestamps):
        for i, frame in enumerate(samples):
            if i == 0:
                dt = 0.0
            else:
                dt = timestamps[i] - timestamps[i - 1]
                if dt <= 0:
                    continue  # skip invalid intervals

            # > Set filter dts before processing this sample
            self.madgwickPalm.Dt = dt
            for f in self.madgwickFingers:
                f.Dt = dt

            # > Run filters on this sample
            self._process_packet(frame)

    def find_optimal_betas(self, beta_range, roll_axes, flex_axes, fist_axes):
        
        # # Convert to numpy arrays if they aren't already
        # beta_array = np.array(beta_range)
        # roll_array = np.array(roll_deltas)
        # flex_array = np.array(flex_deltas)
        # fist_array = np.array(fist_deltas)
        
        # # Find roll value closest to 0 (minimum absolute value)
        # roll_abs = np.abs(roll_array)
        # roll_idx = np.argmin(roll_abs)  # This gives the index directly
        # beta_roll = beta_array[roll_idx]
        
        # # Find flex value closest to 0 (minimum absolute value)
        # flex_abs = np.abs(flex_array)
        # flex_idx = np.argmin(flex_abs)  # This gives the index directly
        # beta_flex = beta_array[flex_idx]

        # # Find fist value closest to 0 (minimum absolute value)
        # fist_abs = np.abs(fist_array)
        # fist_idx = np.argmin(fist_abs)  # This gives the index directly
        # beta_fist = beta_array[fist_idx]
        
        # print(f"Best beta for roll: {beta_roll:.3f} (roll = {roll_array[roll_idx]:.3f}°)")
        # print(f"Best beta for flex: {beta_flex:.3f} (flex = {flex_array[flex_idx]:.3f}°)")
        # print(f"Best beta for fist: {beta_fist:.3f} (fist = {fist_array[fist_idx]:.3f}°)")

        beta_roll = 0
        beta_flex = 0
        beta_fist = 0

        # Compute all dot products
        roll_dots = [np.dot(axis, self.SplayAxis) for axis in roll_axes]
        flex_dots = [np.dot(axis, self.SplayAxis) for axis in flex_axes]
        fist_dots = [np.dot(axis, self.SplayAxis) for axis in fist_axes]

        # Find betas with closest matches
        beta_roll = beta_range[np.argmin(np.abs(roll_dots))]           # closest to 0
        beta_flex = beta_range[np.argmin(np.abs(flex_dots))]           # closest to 0
        beta_fist = beta_range[np.argmin(np.abs(np.array(fist_dots) - 1))]  # closest to 1

        print(f"Best beta for roll: {beta_roll:.3f}")
        print(f"Best beta for flex: {beta_flex:.3f}")
        print(f"Best beta for fist: {beta_fist:.3f}")

        self.plot_DotProducts(beta_range, roll_dots, flex_dots, fist_dots)
 
        return beta_roll, beta_flex, beta_fist

    def plot_DotProducts(self, beta_range, roll_dots, flex_dots, fist_dots):
        # Plot
        plt.figure(figsize=(8, 5))
        plt.plot(beta_range, roll_dots, label='Roll ⋅ Splay')
        plt.plot(beta_range, flex_dots, label='Flex ⋅ Splay')
        plt.plot(beta_range, fist_dots, label='Fist ⋅ Splay')

        # # Highlight closest values
        # plt.axvline(beta_roll, color='r', linestyle='--', label=f'β_roll ≈ {beta_roll:.3f}')
        # plt.axvline(beta_flex, color='g', linestyle='--', label=f'β_flex ≈ {beta_flex:.3f}')
        # plt.axvline(beta_fist, color='b', linestyle='--', label=f'β_fist ≈ {beta_fist:.3f}')

        plt.xlabel('β')
        plt.ylabel('Dot Product with Splay Axis')
        plt.title('Dot Product vs. β')
        plt.legend()
        plt.grid(True)
        plt.show()

    def plot_beta_combined(self, beta_range, roll_deltas, flex_deltas, fist_deltas, optimal_beta=None, title="Beta Optimization"):
        """
        Plot both roll and flex deltas on the same graph
        """
        
        beta_array = np.array(beta_range)
        roll_array = np.array(roll_deltas)
        flex_array = np.array(flex_deltas)
        fist_array = np.array(fist_deltas)
        
        plt.figure(figsize=(12, 6))
        
        # Plot both series
        plt.plot(beta_array, roll_array, 'b-', linewidth=2, label='Roll Delta')
        plt.plot(beta_array, flex_array, 'g-', linewidth=2, label='Flex Delta')
        plt.plot(beta_array, fist_array, 'r-', linewidth=2, label='Fist Delta')
        
        # Mark optimal beta if provided
        if optimal_beta is not None:
            idx_optimal = np.argmin(np.abs(beta_array - optimal_beta))
            plt.axvline(x=optimal_beta, color='r', linestyle='--', linewidth=2, 
                    label=f'Optimal beta = {optimal_beta:.3f}')
            plt.plot(optimal_beta, roll_array[idx_optimal], 'bo', markersize=8, 
                    label=f'Roll = {roll_array[idx_optimal]:.3f}°')
            plt.plot(optimal_beta, flex_array[idx_optimal], 'go', markersize=8, 
                    label=f'Flex = {flex_array[idx_optimal]:.3f}°')
            plt.plot(optimal_beta, fist_array[idx_optimal], 'ro', markersize=8, 
                    label=f'Fist = {fist_array[idx_optimal]:.3f}°')
        
        plt.xlabel('Beta Value', fontsize=12)
        plt.ylabel('Delta from ±90°', fontsize=12)
        plt.title(title, fontsize=14)
        plt.grid(True, alpha=0.3)
        plt.legend()
        plt.tight_layout()
        plt.show()

    # * Compute Roll and Flex axes from calibrated palm quaternions.
    def _compute_Palm_Axes(self):
        """Compute palm roll and flex axes from calibrated poses."""

        self._compute_SplayAxis()
        # self._compute_FistAxis()
        self._compute_RollAxis()
        self._compute_FlexAxis()

        # Orthonormalize the axes
        # axes = np.stack([self.RollAxis, self.FlexAxis, self.SplayAxis], axis=0)
        # Q, _ = np.linalg.qr(axes.T)  # ✅ Transpose for correct QR
        # self.RollAxis = Q[:, 0]
        # self.FlexAxis = Q[:, 1]
        # self.SplayAxis = Q[:, 2]

    def _compute_SplayAxis(self):
        q_splay = self.palmQuatSplay_WorldFrame
        self.SplayAxis, self.SplayAngle = self._quat_rel(q_splay, q_splay)
    
    # def _compute_FistAxis(self):
    #     q_splay = self.palmQuatSplay_WorldFrame
    #     q_fist = self.palmQuatFist_CalibratedFrame
    #     self.FistAxis, self.FistAngle = self._quat_rel(q_splay, q_fist)
    
    def _compute_RollAxis(self):
        q_splay = self.palmQuatSplay_WorldFrame
        q_roll = self.palmQuatRoll_CalibratedFrame
        self.RollAxis, self.RollAngle = self._quat_rel(q_splay, q_roll)

    def _compute_FlexAxis(self):
        q_splay = self.palmQuatSplay_WorldFrame
        q_flex = self.palmQuatFlex_CalibratedFrame
        self.FlexAxis, self.FlexAngle = self._quat_rel(q_splay, q_flex)



    def _average_to_euler(self, samples):
        """Convert averaged frame samples to Euler angles."""
        # Compute the average of the samples
        averaged = np.mean(np.array(samples), axis=0)

        if self.debug:
            print("Averaged Frame:", np.round(averaged, 2))

        # Process the averaged frame into Palm and Fingers and update quaternions
        self._process_packet(averaged)

        return self._madg_to_euler()
    
    def _extract_accel(self, samples):
        """Extract average accelerometer data for palm and fingers from samples."""
        palm_accels = []
        finger_accels = [[] for _ in range(5)]

        for frame in samples:
            P, fingers = self._unwrap_packet(frame)
            palm_accels.append(P[:3])
            for i in range(5):
                finger_accels[i].append(fingers[i][:3])

        return np.mean(np.array(palm_accels), axis=0), [np.mean(np.array(finger_accels[i]), axis=0) for i in range(5)]

    def _finger_ranges_from_calibration(self):
        for i, fname in enumerate(self.FINGER_NAMES):
            q_ref = self.fingerQuats_Splay[i]
            q_curr = self.fingerQuats_Fist[i]  # already corrected in calibrate

            R_rel = self._rel_rotation(q_ref, q_curr)
            axis_local, angle = self._axis_from_q(R_rel)
            axis_world = self._axis_in_world(q_ref, axis_local) if axis_local is not None else None

            self.finger_twist_axes[i] = axis_world
            self.finger_max_angles[i] = angle

    # -------------------------------------------------------
    # ------------------ SENSOR PROCESSING ------------------
    # -------------------------------------------------------
    # * Update Madgwick filters with new sensor data.
    def _process_packet(self, frame):
        """Validate and process one raw sensor data frame."""
        try:
            P, fingers = self._unwrap_packet(frame)
            if np.any(np.isnan(P)) or np.all(P == 0):
                if self.debug:
                    print("Invalid palm data")
                return

            self._update_madgwick(P, fingers)

        except Exception as e:
            if self.debug:
                print(f"Error processing packet: {e}")

    # * Split a single flattened data frame into palm and 5 finger arrays.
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
    
    def _temporal_smooth_palm_angles(self, roll_angle, flex_angle, alpha=0.3):
        """Temporal smoothing for palm angles."""
        current_angles = np.array([roll_angle, flex_angle])
        if not hasattr(self, "_prev_palm_angles"):
            self._prev_palm_angles = current_angles
        else:
            self._prev_palm_angles = alpha * current_angles + (1 - alpha) * self._prev_palm_angles
        
        joint_roll, joint_flex = self._prev_palm_angles
        
        if self.debug:
            print(f"Palm: Roll={np.degrees(joint_roll):.1f}°, Flex={np.degrees(joint_flex):.1f}°")
        
        return joint_roll, joint_flex
    
    # -------------------------------------------------------
    # ------------------- QUATERNION MATH -------------------
    # -------------------------------------------------------

    # * Compute the relative rotation quaternion from q_ref to q_current.
    def _rel_rotation(self, q_ref, q_current):
        r_ref = R.from_quat(q_ref)         # reference rotation object
        r_current = R.from_quat(q_current) # current rotation object
        r_rel = r_ref.inv() * r_current    # relative rotation object
        # r_rel = r_current * r_ref.inv()   # relative rotation object

        q_rel = r_rel.as_quat()            # relative rotation quaternion

        if not self.calibrated:
            if q_rel[3] < 0:  # if scalar part negative, flip
                q_rel = -q_rel

        # angle = np.linalg.norm(R.from_quat(q_rel).as_rotvec()) * (180/np.pi)
        # print(f"Relative rotation: {angle:.2f}°")

        return q_rel # return as quaternion

    # * Extract the axis and angle of rotation from a relative rotation quaternion.
    def _axis_from_q(self, quat, epsilon=1e-6):
        quat = np.array(quat, dtype=np.float64)
        quat /= np.linalg.norm(quat)
        rotvec = R.from_quat(quat).as_rotvec() # Direction of rotvec = axis of rotation
        angle = np.linalg.norm(rotvec)         # Magnitude of rotvec = angle of rotation in radians

        if angle < epsilon: # If angle very small, assume no rotation
            return np.array([1, 0, 0], dtype=np.float64)  # Default axis
        
        axis_local = rotvec / angle # Normalise to get unit axis vector
        
        return axis_local, angle # unit axis of rotation in local frame, angle in radians
    
    # * Convert a local axis to world coordinates using the quaternion.
    def _axis_in_world(self, quat, axis_local):
        rot = R.from_quat(quat)
        axis_world = rot.apply(axis_local)
        return axis_world
    
    #  * Decompose R_rel into twist about axis_local and swing (the rest of the rotation).
    #  * Return twist angle in radians. 
    def _twist_angle(self, quat, axis, epsilon=1e-6):
        q = np.array(quat, dtype=np.float64)
        x, y, z, w = q
        v = np.array([x, y, z]) 
        w = np.clip(w, -1.0, 1.0)  # Ensure w is within valid range for acos

        # > Vector part parallel to axis of rotation
        v_parallel = axis * np.dot(v, axis)
        
        # > Compute twist angle about axis
        norm_v_parallel = np.linalg.norm(v_parallel)

        if norm_v_parallel < epsilon and abs(w) > epsilon:
            return 0.0  # No rotation
        
        # > Convert to radians
        angle = 2 * np.arctan2(norm_v_parallel, w)

        if np.dot(v_parallel, axis) < 0:
            angle = -abs(angle)

        return angle
    
    # # Example usage:
    # q_ref  = [0,0,0,1]                   # replace with your base quaternion
    # q_curr = [0.0, 0.7071, 0.0, 0.7071]  # example
    # R_rel = rel_rotation(q_ref, q_curr)
    # axis_local, angle0 = axis_from_rel(R_rel)
    # axis_world = axis_in_world(axis_local, q_ref) if axis_local is not None else None

    # # Later measurement:
    # q_new = [ ... ]   # new quaternion
    # R_rel_new = rel_rotation(q_ref, q_new)
    # twist = twist_angle_about_axis(R_rel_new, axis_local)  # radians

    # * Compute relative rotation from q_from to q_to as angle (degrees) and axis (unit vector).
    def _quat_rel(self, q_from, q_to):
        """Compute relative rotation from q_from to q_to as angle (degrees) and axis (unit vector)."""
        from scipy.spatial.transform import Rotation as R
        import numpy as np

        q_from = R.from_quat(q_from)
        q_to   = R.from_quat(q_to)
        
        q_rel = q_to * q_from.inv()
        angle = q_rel.magnitude()  # radians

        if angle < 1e-8:
            axis = np.array([1.0, 0.0, 0.0])  # arbitrary axis for near-zero rotation
        else:
            axis = q_rel.as_rotvec() / angle

        return axis, np.degrees(angle)

    def detect_and_correct_flips(self, finger_accel_splay, finger_accel_fist, finger_quats, threshold=0.0):
        """
        Detect fingers that flipped upside down between splay and fist using accelerometers,
        and correct their quaternions by a 180° rotation about an axis perpendicular to the palm.
        
        Args:
            finger_accel_splay: list of np.array (3,), average accel per finger in splay
            finger_accel_fist: list of np.array (3,), average accel per finger in fist
            finger_quats: list of np.array (4,), quaternions for each finger in fist
            threshold: float, dot product threshold for detecting flip (default 0.0)
        
        Returns:
            corrected_quats: list of np.array (4,), quaternions after correcting flips
            flips_detected: list of bool, True if flip was corrected
        """
        corrected_quats = []
        flips_detected = []

        for a_splay, a_fist, q in zip(finger_accel_splay, finger_accel_fist, finger_quats):
            # Compare direction along dominant axis (here we use the normed accel vector)
            a_splay_norm = a_splay / (np.linalg.norm(a_splay) + 1e-8)
            a_fist_norm = a_fist / (np.linalg.norm(a_fist) + 1e-8)
            dot = np.dot(a_splay_norm, a_fist_norm)

            if dot < threshold:
                # Flip detected: rotate quaternion 180° about an axis perpendicular to palm
                # Compute rotation axis from splay → fist accel vectors
                axis = np.cross(a_splay_norm, a_fist_norm)
                if np.linalg.norm(axis) < 1e-6:
                    # fallback if vectors are (anti-)parallel
                    axis = np.array([1.0, 0.0, 0.0])
                else:
                    axis /= np.linalg.norm(axis)
                rot = R.from_rotvec(np.pi * axis)
                q_corr = (R.from_quat(q) * rot).as_quat()
                corrected_quats.append(q_corr)
                flips_detected.append(True)
            else:
                corrected_quats.append(q)
                flips_detected.append(False)

        return corrected_quats, flips_detected

    # --------------------------------------------------------
    # ------------------ QUATERNION UPDATES ------------------
    # --------------------------------------------------------
    # * Update Madgwick filters with new sensor data and update all quaternions.
    # * Apply freeze logic to skip updates if motion is very small.

    # ========================================================================
    # CORRECTED QUATERNION UPDATE AND JOINT ANGLE EXTRACTION
    # ========================================================================

    # * Convert quaternions from SciPy [x,y,z,w] to Madgwick [w,x,y,z] format.
    def _scipy_to_madgwick(self):
        """Convert quaternions from SciPy [x,y,z,w] to Madgwick [w,x,y,z] format."""
        self.palmQuat_WorldFrame = np.array([
            self.palmQuat_WorldFrame[3],  # w
            self.palmQuat_WorldFrame[0],  # x
            self.palmQuat_WorldFrame[1],  # y
            self.palmQuat_WorldFrame[2],  # z
        ])
        
        for i in range(5):
            self.fingerQuats_WorldFrame[i] = np.array([
                self.fingerQuats_WorldFrame[i][3],  # w
                self.fingerQuats_WorldFrame[i][0],  # x
                self.fingerQuats_WorldFrame[i][1],  # y
                self.fingerQuats_WorldFrame[i][2],  # z
            ])

    # * Convert quaternions from Madgwick [w,x,y,z] to SciPy [x,y,z,w] format.
    def _madgwick_to_scipy(self):
        """Convert quaternions from Madgwick [w,x,y,z] to SciPy [x,y,z,w] format."""
        # Normalize and reorder palm quaternion
        self.palmQuat_WorldFrame /= np.linalg.norm(self.palmQuat_WorldFrame)
        self.palmQuat_WorldFrame = np.array([
            self.palmQuat_WorldFrame[1],  # x
            self.palmQuat_WorldFrame[2],  # y
            self.palmQuat_WorldFrame[3],  # z
            self.palmQuat_WorldFrame[0],  # w
        ])
        
        # Normalize and reorder finger quaternions
        for i in range(5):
            self.fingerQuats_WorldFrame[i] /= np.linalg.norm(self.fingerQuats_WorldFrame[i])
            self.fingerQuats_WorldFrame[i] = np.array([
                self.fingerQuats_WorldFrame[i][1],  # x
                self.fingerQuats_WorldFrame[i][2],  # y
                self.fingerQuats_WorldFrame[i][3],  # z
                self.fingerQuats_WorldFrame[i][0],  # w
            ])

    # * Update Madgwick filters with new sensor data and update all quaternions.
    def _update_madgwick(self, palmRaw, fingersRaw):
        """
        Update Madgwick filters with new sensor data and update all quaternions.
        Apply freeze logic to skip updates if motion is very small.
        """
        # > Convert to Madgwick format [w,x,y,z]
        if not self.firstRun:
            self._scipy_to_madgwick()
        
        # # > Check for motion
        # gyr_norm = np.linalg.norm(palmRaw[3:6])
        # acc_norm = np.linalg.norm(palmRaw[:3])
        
        # if gyr_norm < 0.05 and abs(acc_norm - 1.0) < 0.05:
        #     # > Skip update for very small motion
        #     self._madgwick_to_scipy()  # Still convert back
        #     return
        
        # > Update palm
        acc, gyr, mag = palmRaw[:3], palmRaw[3:6], palmRaw[6:9]
        if np.linalg.norm(mag) < 0.1 or np.linalg.norm(mag) > 2:
            self.palmQuat_WorldFrame = self.madgwickPalm.updateIMU(
                self.palmQuat_WorldFrame, gyr, acc
            )
        else:
            self.palmQuat_WorldFrame = self.madgwickPalm.updateMARG(
                self.palmQuat_WorldFrame, gyr, acc
            )
        
        # > Update fingers
        for i in range(5):
            a, g = fingersRaw[i, :3], fingersRaw[i, 3:]
            if np.linalg.norm(g) < 0.05 and np.linalg.norm(a) < 0.05:
                continue  # Skip if no motion
            self.fingerQuats_WorldFrame[i] = self.madgwickFingers[i].updateIMU(
                self.fingerQuats_WorldFrame[i], g, a
            )
        
        # > Convert back to SciPy format [x,y,z,w]
        self._madgwick_to_scipy()
        
        # # > Update all quaternions to calibrated frame
        # self._update_all_quats()

        self.firstRun = False


    def _updatePalm(self):
        """Update calibrated frame palm quaternion."""
        if self.calibrated:
            # Convert to calibrated frame
            self.palmQuat_CalibratedFrame = self._makeRelative(self.palmQuat_WorldFrame)
            self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame) 
            self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()
        else:
            self.palmQuat_CalibratedFrame = self.palmQuat_WorldFrame.copy()
            self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame)
            self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()


    def _updateFingers(self):
        """
        Compute finger orientation change from calibrated splay pose.
        Result represents how much each finger has rotated relative to palm
        since calibration (splay position).
        """
        for i in range(5):
            if self.calibrated:
                # Current orientations (world frame)
                finger_rot_world = R.from_quat(self.fingerQuats_WorldFrame[i])
                palm_rot_world = R.from_quat(self.palmQuat_WorldFrame)
                
                # Calibrated orientations (world frame) 
                finger_rot_calib = R.from_quat(self.fingerQuats_Calibrated_Splay[i])
                palm_rot_calib = self.palmQuat_Calibrated_RotObj
                
                # Finger relative to palm at calibration (splay pose)
                finger_rel_palm_calib = palm_rot_calib.inv() * finger_rot_calib
                
                # Finger relative to palm now
                finger_rel_palm_now = palm_rot_world.inv() * finger_rot_world
                
                # Change in relative orientation (this is the joint rotation)
                delta_rotation = finger_rel_palm_calib.inv() * finger_rel_palm_now
                
                self.fingerQuats_CalibratedFrame[i] = delta_rotation.as_quat()
                self.fingerQuats_CalibratedFrame_RotObj[i] = delta_rotation
                self.fingerQuats_CalibratedFrame_RotObj_inv[i] = delta_rotation.inv()
            else:
                # Before calibration, just copy world-frame quats
                self.fingerQuats_CalibratedFrame[i] = self.fingerQuats_WorldFrame[i].copy()
                self.fingerQuats_CalibratedFrame_RotObj[i] = R.from_quat(self.fingerQuats_WorldFrame[i])
                self.fingerQuats_CalibratedFrame_RotObj_inv[i] = self.fingerQuats_CalibratedFrame_RotObj[i].inv()

    def _update_all_quats(self):
        """Update all quaternions to calibrated frame."""
        self._updatePalm()
        self._updateFingers()

    # --------------------------------------------------------
    # ------------------- EULER CONVERSION -------------------
    # --------------------------------------------------------
    def _madg_to_euler(self):
        """Compute Euler angles for palm + fingers relative to palm with smoothing and deadband."""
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

    def _smooth_euler(self, eulers, alpha=0.5):
        alpha = 0.2  # smoothing factor
        deadband = 0.5  # degrees

        for i in range(6):
            if self.euler[i] is None:
                self.euler[i] = eulers[i]
            else:
                # --- prevent 180° wraparound ---
                diff = np.abs(eulers[i] - self.euler[i])
                eulers[i][diff > 180] -= np.sign(eulers[i][diff > 180]) * 360

                # > Apply smoothing (lowpass filter)
                smoothed = alpha * np.array(eulers[i]) + (1 - alpha) * np.array(self.euler[i])

                # > Apply deadband: ignore tiny changes
                delta = np.abs(smoothed - self.euler[i])
                smoothed[delta < deadband] = self.euler[i][delta < deadband]

                self.euler[i] = smoothed

    # -------------------------------------------------------
    # --- JOINT MAPPING ---
    # -------------------------------------------------------

    # def _palm_to_joint_angles(self, alpha=0.3):
    #     """
    #     Compute wrist joint angles using calibrated roll and flex axes.
    #     Projects current palm rotation onto the two wrist DoF axes.
        
    #     Args:
    #         alpha: temporal smoothing factor (0 < alpha <= 1)
        
    #     Returns:
    #         dict: {39: roll_angle, 40: flex_angle} in radians
    #     """
    #     if not self.calibrated:
    #         return {39: 0.0, 40: 0.0}
        
    #     # Get current palm orientation relative to calibrated pose
    #     R_rel = R.from_quat(self.palmQuat_CalibratedFrame)
        
    #     # Get rotation vector (axis * angle)
    #     rotvec = R_rel.as_rotvec()
    #     angle = np.linalg.norm(rotvec)
        
    #     if angle < 1e-8:
    #         roll_angle, flex_angle = 0.0, 0.0
    #     else:
    #         # Transform calibrated axes from world frame to calibrated frame
    #         roll_axis_calib = self.palmQuat_Calibrated_RotObj.inv().apply(self.RollAxis)
    #         flex_axis_calib = self.palmQuat_Calibrated_RotObj.inv().apply(self.FlexAxis)
            
    #         # Project rotation vector onto each wrist axis
    #         roll_angle = np.dot(rotvec, roll_axis_calib)
    #         flex_angle = np.dot(rotvec, flex_axis_calib)
        
    #     # Apply URDF joint limits
    #     roll_angle = np.clip(roll_angle, -3.14159, 1.5708)
    #     flex_angle = np.clip(flex_angle, -1.570796, 1.570796)
        
    #     # Temporal smoothing to reduce jitter
    #     current_angles = np.array([roll_angle, flex_angle])
    #     if not hasattr(self, "_prev_palm_angles"):
    #         self._prev_palm_angles = current_angles
    #     else:
    #         self._prev_palm_angles = alpha * current_angles + (1 - alpha) * self._prev_palm_angles
        
    #     joint_roll, joint_flex = self._prev_palm_angles
        
    #     if self.debug:
    #         print(f"Palm: Roll={np.degrees(joint_roll):.1f}°, Flex={np.degrees(joint_flex):.1f}°")
        
    #     return {39: joint_roll, 40: joint_flex}

    def _angle_about_axis(self, R_rel, axis):
        """
        Extract rotation angle about a specific axis from a rotation.
        Uses twist-swing decomposition.
        """
        # Get quaternion
        q = R_rel.as_quat()  # [x, y, z, w]
        x, y, z, w = q
        
        # Project quaternion onto axis
        v = np.array([x, y, z])
        v_parallel = axis * np.dot(v, axis)
        
        # Twist angle
        angle = 2 * np.arctan2(np.linalg.norm(v_parallel), w)
        
        # Correct sign
        if np.dot(v_parallel, axis) < 0:
            angle = -angle
        
        return angle

    def _palm_to_joint_angles(self, alpha=0.3):

        if not self.calibrated:
            return {39: 0.0, 40: 0.0}
        
        # Get current palm orientation relative to calibrated pose
        R_rel = self.palmQuat_CalibratedFrame_RotObj
        roll_axis = self.RollAxis / np.linalg.norm(self.RollAxis)
        flex_axis = self.FlexAxis / np.linalg.norm(self.FlexAxis)

        roll_angle = self._angle_about_axis(R_rel, roll_axis)
        flex_angle = self._angle_about_axis(R_rel, flex_axis)

        # > Clip to URDF joint limits
        roll_angle = np.clip(roll_angle, -3.14159, 1.5708)
        flex_angle = np.clip(flex_angle, -1.570796, 1.570796)

        # joint_roll, joint_flex = self._temporal_smooth_palm_angles(roll_angle, flex_angle)

        # return {39: joint_roll, 40: joint_flex}
        return {39: roll_angle, 40: flex_angle}
    

    def _finger_to_joint_angles(self):
        """
        Compute finger joint angles by:
        1. Getting finger delta rotation from _updateFingers (already computed)
        2. Extracting twist angle about the calibrated twist axis
        3. Normalizing by max calibrated angle
        4. Distributing across 3 joints proportionally
        
        Returns:
            dict: {joint_id: angle_in_radians} for all finger joints
        """
        joint_angles = {}
        
        for i, fname in enumerate(self.FINGER_NAMES):
            # Get delta rotation (already in correct frame from _updateFingers)
            delta_quat = self.fingerQuats_CalibratedFrame[i]
            
            # Get calibration data
            axis_world = self.finger_twist_axes[i]
            max_angle = self.finger_max_angles[i]
            
            if axis_world is None or max_angle < 1e-3:
                if self.debug:
                    print(f"Warning: {fname} calibration data missing")
                continue
            
            # Transform twist axis to match the frame of delta_quat
            # Since delta_quat represents rotation in palm-relative coordinates,
            # we need the axis in the calibrated palm frame
            axis_calib = self.palmQuat_Calibrated_RotObj.inv().apply(axis_world)
            
            # Extract twist angle about the finger's main axis
            twist_angle = self._twist_angle(delta_quat, axis_calib)  # radians
            
            # Normalize by max calibrated angle
            normalized_flexion = twist_angle / max_angle
            
            # Clamp to reasonable range (allow slight overshoot)
            if fname != "F5":  # Not thumb
                normalized_flexion = np.clip(normalized_flexion, -0.1, 1.2)
            
            # Get joint IDs and ranges for this finger
            joints = self.finger_joint_mapping[fname]
            ranges = self.joint_ranges[fname]
            
            # Distribute angle across the 3 joints proportionally
            if fname == "F5":  # Thumb - special handling
                # Thumb rotation joint (abduction/adduction)
                thumb_rotation = np.clip(normalized_flexion * ranges[0], 0, ranges[0])
                joint_angles[joints[0]] = thumb_rotation
                
                # Thumb flexion joints
                thumb_flex = np.clip(normalized_flexion, 0, 1)
                joint_angles[joints[1]] = thumb_flex * ranges[1]
                joint_angles[joints[2]] = thumb_flex * ranges[2]
            else:
                # Regular fingers - distribute proportionally
                # Clamp to positive (fingers can't extend beyond splay)
                normalized_flexion = max(0, normalized_flexion)
                joint_angles[joints[0]] = normalized_flexion * ranges[0]  # proximal
                joint_angles[joints[1]] = normalized_flexion * ranges[1]  # intermediate
                joint_angles[joints[2]] = normalized_flexion * ranges[2]  # distal
            
            # if self.debug:
            #     print(f"{fname}: twist={np.degrees(twist_angle):.1f}°, "
            #         f"norm={normalized_flexion:.2f}, "
            #         f"joints=[{np.degrees(joint_angles[joints[0]]):.1f}°, "
            #         f"{np.degrees(joint_angles[joints[1]]):.1f}°, "
            #         f"{np.degrees(joint_angles[joints[2]]):.1f}°]")
        
        return joint_angles


    def frame_to_joint_angles(self, frame):
        """
        Main entry point: converts raw sensor frame to URDF joint angles.
        
        Args:
            frame: raw sensor data array
        
        Returns:
            dict: {joint_id: angle_in_radians} for all joints
        """
        # Process sensor data and update quaternions
        self._process_packet(frame)
        
        if not self.calibrated:
            return self._fallback_joint_mapping()
        
        # Compute joint angles
        palm_angles = self._palm_to_joint_angles(alpha=0.3)
        # finger_angles = self._finger_to_joint_angles()
        
        # Combine all joints
        joint_angles = {}
        joint_angles.update(palm_angles)
        # joint_angles.update(finger_angles)
        
        # # Optional: global temporal smoothing
        # if not hasattr(self, 'prev_joint_angles'):
        #     self.prev_joint_angles = joint_angles.copy()
        # else:
        #     alpha_global = 0.5
        #     for j in joint_angles:
        #         joint_angles[j] = (alpha_global * joint_angles[j] + 
        #                         (1 - alpha_global) * self.prev_joint_angles.get(j, joint_angles[j]))
        #     self.prev_joint_angles = joint_angles.copy()
        
        return joint_angles




    def _fallback_joint_mapping(self):
        """Simple fallback when calibration data not available."""
        joints = {}
        eulers = self._madg_to_euler()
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
    def getEuler(self):
        """Return current Euler angles as dictionary."""
        return {
            "Palm": self.euler[0],
            "Fingers": {name: self.euler[i + 1] for i, name in enumerate(self.FINGER_NAMES)}
        }

    def getQuats(self):
        """Return current quaternions as dictionary."""
        return {
            "Palm": self.palmQuat_CalibratedFrame,
            "Fingers": {name: self.fingerQuats_CalibratedFrame[i] for i, name in enumerate(self.FINGER_NAMES)}
        }

    def get_calibration_status(self):
        if not self.calibrated:
            return "Not calibrated"
        msg = "Calibration ranges:\n"
        for i, name in enumerate(["Palm"] + self.FINGER_NAMES):
            s, f = np.array(self.SplayPosEuler[i]), np.array(self.FistPosEuler[i])
            msg += f"{name}: Pitch range = {(s[1] - f[1]):.2f}°\n"
        return msg
    
    def debug_finger_state(self, finger_name="F4"):
        """Print detailed state for one finger to debug coordinate frames."""
        if not self.calibrated:
            print("Not calibrated yet")
            return
        
        i = self.FINGER_NAMES.index(finger_name)
        
        print(f"\n{'='*60}")
        print(f"DEBUG: Finger {finger_name} ({self.FINGER_TO_NAME[finger_name]})")
        print(f"{'='*60}")
        
        # World frame
        print(f"World frame quat: {np.round(self.fingerQuats_WorldFrame[i], 3)}")
        print(f"Calibrated splay (world): {np.round(self.fingerQuats_Calibrated_Splay[i], 3)}")
        
        # Calibrated frame
        print(f"Calibrated frame quat: {np.round(self.fingerQuats_CalibratedFrame[i], 3)}")
        
        # Axes
        print(f"Twist axis (world): {np.round(self.finger_twist_axes[i], 3)}")
        axis_calib = self.palmQuat_Calibrated_RotObj.inv().apply(self.finger_twist_axes[i])
        print(f"Twist axis (calibrated): {np.round(axis_calib, 3)}")
        
        # Angles
        print(f"Max calibrated angle: {np.degrees(self.finger_max_angles[i]):.1f}°")
        
        # Current computation
        q_ref_world = self.fingerQuats_Calibrated_Splay[i]
        q_ref_calib = self.palmQuat_Calibrated_RotObj.inv().apply(
            R.from_quat(q_ref_world)
        ).as_quat()
        
        R_rel = R.from_quat(q_ref_calib).inv() * R.from_quat(self.fingerQuats_CalibratedFrame[i])
        twist = self._twist_angle(R_rel.as_quat(), axis_calib)
        
        print(f"Current twist angle: {np.degrees(twist):.1f}°")
        print(f"Normalized flexion: {(twist / self.finger_max_angles[i]):.2f}")
        print(f"{'='*60}\n")

    def plotHandAxes(self):
        axes1 = self.SplayAxis
        axes2 = self.RollAxis
        axes3 = self.FlexAxis

        fig = plt.figure()
        ax = fig.add_subplot(111, projection='3d')

        origin = np.zeros(3)

        # Plot world axes in light grey
        # ax.quiver(*origin, *world_x, color='lightgrey', linewidth=1, arrow_length_ratio=0.1, label='World X')
        # ax.quiver(*origin, *world_y, color='lightgrey', linewidth=1, arrow_length_ratio=0.1, label='World Y')
        # ax.quiver(*origin, *world_z, color='lightgrey', linewidth=1, arrow_length_ratio=0.1, label='World Z')

        # Plot your three vectors
        ax.quiver(*origin, *axes1, color='r', linewidth=2, arrow_length_ratio=0.1, label='Splay Axis')
        ax.quiver(*origin, *axes2, color='g', linewidth=2, arrow_length_ratio=0.1, label='Roll Axis')
        ax.quiver(*origin, *axes3, color='b', linewidth=2, arrow_length_ratio=0.1, label='Flex Axis')

        # Set axes limits and labels
        ax.set_xlim([-1, 1])
        ax.set_ylim([-1, 1])
        ax.set_zlim([-1, 1])
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        ax.set_box_aspect([1,1,1])

        ax.legend()
        plt.show()
