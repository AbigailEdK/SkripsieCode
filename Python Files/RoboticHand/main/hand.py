import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation as R
import matplotlib.pyplot as plt
import csv
import re
import os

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
        self.currentSimCalibQuats = []
        self.currentSimWorldQuats = []
        self.currentSimRotAngles = []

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
        self.madgBeta = 0.15  # Madgwick filter gain
        self.betaTest = 0.15  # For beta tuning

        # === FILTERS ===
        self.madgwickPalm = Madgwick(beta=self.madgBeta, frequency=sample_rate)
        self.madgwickFingers = [Madgwick(beta=self.madgBeta, frequency=sample_rate) for _ in range(5)]

        # > Test filters for beta tuning
        self.madgwickTest = Madgwick(beta=self.betaTest, frequency=sample_rate)

        # === STATE VARIABLES ===
        self.euler = [np.zeros(3)] * 6

        # > Anchor quaternions from calibration (Does not change after calibration)
        self.palmQuat_Calibrated = np.array([0, 0, 0, 1], dtype=np.float64)
        self.palmQuat_Calibrated_RotObj = R.from_quat(self.palmQuat_Calibrated)
        self.palmQuat_Calibrated_RotObj_inv = self.palmQuat_Calibrated_RotObj.inv()

        self.fingerQuats_Calibrated = [np.array([0, 0, 0, 1], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_Calibrated_RotObj = [R.from_quat(q) for q in self.fingerQuats_Calibrated]
        self.fingerQuats_Calibrated_RotObj_inv = [r.inv() for r in self.fingerQuats_Calibrated_RotObj]

        self.fingerQuats_Calibrated_Fist = [np.array([0, 0, 0, 1], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_Calibrated_Fist_RotObj = [R.from_quat(q) for q in self.fingerQuats_Calibrated_Fist]
        self.fingerQuats_Calibrated_Fist_RotObj_inv = [r.inv() for r in self.fingerQuats_Calibrated_Fist_RotObj]

        # > Current incoming palm quaternion
        self.palmQuat_WorldFrame = np.array([0, 0, 0, 1], dtype=np.float64)

        # > Previous quaternions for continuity checks (avoid sign-flip jumps)
        self._prev_palm_quat = None
        self._prev_finger_quats = [None] * 5
        # > Previous output rot angle for rate-limiting / smoothing
        self._prev_rot_angle = None

        # > Updated current palm quaternion into calibrated frame
        self.palmQuat_CalibratedFrame = np.array([0, 0, 0, 1], dtype=np.float64)
        self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame)
        self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()

        # > Current incoming finger quaternions
        self.fingerQuats_WorldFrame = [np.array([0, 0, 0, 1], dtype=np.float64) for _ in range(5)]
        
        # > Updated current finger quaternions into calibrated frame
        self.fingerQuats_CalibratedFrame = [np.array([0, 0, 0, 1], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_CalibratedFrame_RotObj = [R.from_quat(q) for q in self.fingerQuats_CalibratedFrame]
        self.fingerQuats_CalibratedFrame_RotObj_inv = [r.inv() for r in self.fingerQuats_CalibratedFrame_RotObj]    
        
        # === CALIBRATION ===
        self.SplayPosEuler = [None] * 6
        self.FistPosEuler = [None] * 6
        self.calibrated = False
        self.firstRun = True
        self.firstRunTest = True

        # > Test filters for beta tuning
        self.testQuat_WorldFrame = np.array([0, 0, 0, 1], dtype=np.float64)

        # > Palm axis calibration variables
        self.palmQuatSplay_WorldFrame = np.array([0, 0, 0, 1], dtype=np.float64)
        self.palmQuatRoll_WorldFrame = np.array([0, 0, 0, 1], dtype=np.float64)
        self.palmQuatFlex_WorldFrame = np.array([0, 0, 0, 1], dtype=np.float64)
        self.palmQuat_Fist = np.array([1, 0, 0, 0], dtype=np.float64)

        # > Finger axis calibration variables
        self.fingerQuats_Splay = [np.array([0, 0, 0, 1], dtype=np.float64) for _ in range(5)]
        self.fingerQuats_Fist = [np.array([0, 0, 0, 1], dtype=np.float64) for _ in range(5)]

        # todo Add third calibration routine just for thumb movements
        self.fingerQuats_Thumb_Splay= np.array([0, 0, 0, 1], dtype=np.float64)
        self.fingerQuats_Thumb_Rotated = np.array([0, 0, 0, 1], dtype=np.float64)

        self.finger_twist_axes = np.array([None] * 5)  # axis of rotation for each finger in world frame
        self.RollAxis = np.array([0, 0, 0], dtype=np.float64)  # axis of rotation for palm roll in world frame
        self.FlexAxis = np.array([0, 0, 0], dtype=np.float64)  # axis of rotation for palm flex in world frame
        self.finger_max_angles = np.array([0] * 5)    # maximum rotation angle for each finger in radians

# region CALIBRATION
    # -------------------------------------------------------
    # --------------------- CALIBRATION ---------------------
    # -------------------------------------------------------
    # * Calibrate splay and fist positions, with flip correction, to compute max finger angles and twist axes.
    def calibrate(self, splaySamples, splayTimes, moveSamples, moveTimes):
    # def calibrate(self, splaySamples, splayTimes):

        # === EXTRACT ACCEL DATA ===
        # > Extract average accelerometer data for palm and fingers for flip detection in fingers and palm
        self.palmAcc_Splay, self.fingerAcc_Splay = self._extract_accel(splaySamples) 
        # self.palmAcc_Fist, self.fingerAcc_Fist = self._extract_accel(fistSamples) 
        # self.palmAcc_Roll, self.fingerAcc_Roll = self._extract_accel(rollSamples)   
        # self.palmAcc_Flex, self.fingerAcc_Flex = self._extract_accel(flexSamples)

        # === OPTIMIZE BETA ===
        # > Find optimal beta for convergence, stability, lag, and drift
        # numsamples = 500
        # self.madgBeta = self._tune_beta_advanced(splaySamples[:numsamples], splayTimes[:numsamples], moveSamples[:numsamples], moveTimes[:numsamples])
        # self.plotAngularDifsPerSample(beta_indices = [0, 10, 20, 30, 40, 50, 60, 70, 80])  # Plot angular differences for selected beta values
        # self.plotAngularDifsPerBeta()  # Plot final angular differences vs beta
        # self._plotBetaTuning(self.BetaTuningResults)

        # > Run filters with optimal beta value to get final calibration data
        # self._runCalibrations(splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes)
        
        self.madgBeta = 0.35
        self._runCalibrations(splaySamples, splayTimes)

        # === PRINT CALIBRATION DATA ===
        # if self.debug:
            # print("================= Calibration Data =================")
            # print("Palm Accel Splay:", np.round(self.palmAcc_Splay, 3))
            # print("Palm Accel Fist:", np.round(self.palmAcc_Fist, 3))
            # print("Palm Accel Roll:", np.round(self.palmAcc_Roll, 3))
            # print("Palm Accel Flex:", np.round(self.palmAcc_Flex, 3))
            # print("----------------------------------------------------")

            # for i, fname in enumerate(self.FINGER_NAMES):
            #     print(f"Finger {fname} ({self.FINGER_TO_NAME[fname]}) Accel Splay:", np.round(self.fingerAcc_Splay[i], 3))
            #     print(f"Finger {fname} ({self.FINGER_TO_NAME[fname]}) Accel Fist:", np.round(self.fingerAcc_Fist[i], 3)) 
            
            # print("-------------------------SPLAY DATA---------------------------")
            # print("Palm splay quaternion:", np.round(self.palmQuatSplay_WorldFrame, 3))
            # print("Finger Quaternions (splay):", [np.round(q, 2) for q in self.fingerQuats_Splay])
            # print("Rotation angle (degrees):", self.SplayAngle)
            # print("Rotation axis (world frame):", np.round(self.SplayAxis, 3))
            # print("Dot product with Splay axis:", np.dot(self.SplayAxis, self.SplayAxis))
            
            # print("--------------------------FIST DATA--------------------------")
            # print("Palm fist quaternion (World Frame):", np.round(self.palmQuatFist_WorldFrame, 3))
            # print("Palm fist quaternion (Calibrated Frame):", np.round(self.palmQuatFist_CalibratedFrame, 3))
            # print("Finger Quaternions (fist, corrected):", [np.round(q, 2) for q in self.fingerQuats_Fist])
            # print("Rotation angle (degrees):", self.FistAngle)
            # print("Rotation angle delta (degrees):", 0-self.FistAngle)
            # print("Fist rotation axis (calibrated frame):", np.round(self.FistAxis, 3))
            # print("Dot product with Splay axis:", np.dot(self.FistAxis, self.SplayAxis))
            
            # print("--------------------------ROLL DATA--------------------------")
            # print("Palm roll quaternion (World Frame):", np.round(self.palmQuatRoll_WorldFrame, 3))
            # print("Palm roll quaternion (Calibrated Frame):", np.round(self.palmQuatRoll_CalibratedFrame, 3))
            # print("Rotation angle (degrees):", self.RollAngle)
            # print("Optimal beta (roll):", optimal_beta_roll)
            # print("Rotation angle delta (degrees):", roll_delta)
            # print("Roll rotation axis (calibrated frame):", np.round(self.RollAxis, 3))
            # print("Dot product with Splay axis:", np.dot(self.RollAxis, self.SplayAxis))
            # print("Roll, Yaw, Pitch angles (degrees):", R.from_quat(self.palmQuatRoll_CalibratedFrame).as_euler('xyz', degrees=True))
            
            # print("--------------------------FLEX DATA--------------------------")
            # print("Palm flex quaternion (World Frame):", np.round(self.palmQuatFlex_WorldFrame, 3))
            # print("Palm flex quaternion (Calibrated Frame):", np.round(self.palmQuatFlex_CalibratedFrame, 3))
            # print("Rotation angle (degrees):", self.FlexAngle)
            # print("Optimal beta (flex):", optimal_beta_flex)
            # print("Rotation angle delta (degrees):", flex_delta)
            # print("Flex rotation axis (calibrated frame):", np.round(self.FlexAxis, 3))
            # print("Dot product with Splay axis:", np.dot(self.FlexAxis, self.SplayAxis))
            # print("Dot product with Roll axis:", np.dot(self.FlexAxis, self.RollAxis))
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
            # print("=====================================================")

        # self.plot_beta_combined(beta_range, np.abs(roll_deltas), np.abs(flex_deltas), np.abs(fist_deltas), optimal_beta=None, title="Beta Optimization")

        self.calibrated = True

    # def _runCalibrations(self, splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes):
    def _runCalibrations(self, splaySamples, splayTimes):

        # === SPLAYED HAND ===
        self._reset_filters()

        # > Record quaternions for splay position in world frame
        self._processSamples(splaySamples, splayTimes) 
        self.palmQuatSplay_WorldFrame = self.palmQuat_WorldFrame.copy()
        self.fingerQuats_Splay = [q.copy() for q in self.fingerQuats_WorldFrame]
            
        # > Define splay position as the anchor for all other movement
        self._setAnchors()  

        # # === FIST HAND ===
        # self._reset_filters()

        # # > Record quaternions for fist position in world frame
        # self._processSamples(fistSamples, fistTimes)
        # self.palmQuatFist_WorldFrame = self.palmQuat_WorldFrame.copy()
        # self.palmQuatFist_CalibratedFrame = self._makeRelative(self.palmQuatFist_WorldFrame)

        # # todo Note finger quaternions for finger rotation axes
        
        # # #  Detect and correct flipped fingers using accelerometer data
        # # self.fingerQuats_Fist, flips = self.detect_and_correct_flips(
        # #     finger_accel_splay=self.fingerAcc_Splay,
        # #     finger_accel_fist=self.fingerAcc_Fist,
        # #     finger_quats=self.fingerQuats_Fist
        # #     )

        # # #  Compute full finger angle ranges with flip correction
        # # self._finger_ranges_from_calibration()

        # # === ROLLED HAND ===
        # self._reset_filters()

        # # > Record quaternions for rolled position in world frame
        # self._processSamples(rollSamples, rollTimes)
        # self.palmQuatRoll_WorldFrame = self.palmQuat_WorldFrame.copy()
        # self.palmQuatRoll_CalibratedFrame = self._makeRelative(self.palmQuatRoll_WorldFrame)

        # # === FLEXED HAND ===
        # self._reset_filters()

        # # > Record quaternions for flexed position in world frame
        # self._processSamples(flexSamples, flexTimes)
        # self.palmQuatFlex_WorldFrame = self.palmQuat_WorldFrame.copy()
        # self.palmQuatFlex_CalibratedFrame = self._makeRelative(self.palmQuatFlex_WorldFrame)

        # === RESET TO START POSITION ===
        # self._reset_filters()
        # self._processSamples(splaySamples, splayTimes) # Reset to splay position after calibration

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

    # * Convert a world frame quaternion to the calibrated frame.
    def _makeRelative(self, q_curr):
        rot_current = R.from_quat(q_curr)
        rot_new = self.palmQuat_Calibrated_RotObj_inv * rot_current 
        return rot_new.as_quat()
    
    # * Process calibration samples with their corresponding timestamps.
        # | Takes in a list of samples and their timestamps, updates filters accordingly, 
        # | divides them into frames, and processes each individually. 
    def _processSamples(self, samples, timestamps, runtype="Normal"):
        for i, frame in enumerate(samples):
            if i == 0:
                dt = 0.0
            else:
                dt = timestamps[i] - timestamps[i - 1]
                if dt <= 0:
                    continue  # skip invalid intervals

            # > Set filter dts before processing this sample
            if not self.calibrated:
                self.madgwickTest.Dt = dt
            else:
                self.madgwickPalm.Dt = dt
                for f in self.madgwickFingers:
                    f.Dt = dt

            # > Run filters on this frame
            self._process_packet(frame, runtype)

    # * Tune β parameter of Madgwick filter using stationary and motion data.
        # | Uses multiple criteria: convergence speed, stability during stationary, and lag during motion.
        # | Returns the beta value that optimally balances these factors, set at calibration time.
    def _tune_beta_advanced(self, stationary_data, stationary_timestamps, motion_data, motion_timestamps):
        beta_candidates = np.arange(0.01, 0.9, 0.01)
        self.BetaTuningResults = []
        self.numSamples = len(stationary_data)
        self.finalAngularDiffs = []
        self.penultimateAngularDiffs = []
        self.penpenultimateAngularDiffs = []
        self.pickDifs = []
        self.finalDiff = 0.0
        self.allAngularDiffCollated = []

        def ema_smooth(series, alpha=0.1):
            """Exponential moving average smoothing of a 1D array."""
            series = np.array(series)
            smoothed = np.zeros_like(series)
            smoothed[0] = series[0]
            for t in range(1, len(series)):
                smoothed[t] = alpha * series[t] + (1 - alpha) * smoothed[t - 1]
            return smoothed

        for beta in beta_candidates:
            self.betaTest = beta

            # > Test 1: Stability (variance during stationary)
            self._reset_TestFilter()
            self.stabilityQuaternions = []
            
            self._processSamples(stationary_data, stationary_timestamps, "StabilityTest")
            stability = np.mean(np.var(np.array(self.stabilityQuaternions), axis=0))
            
            # > Test 2: Convergence speed (stationary data)
            self.finalQuat = self.testQuat_WorldFrame.copy()
            self._reset_TestFilter()
            self.pickDifsFrame = []
            self.angularDiffHistory = []
            self.testCounter = 0
            self.convergenceTime = 0
            self.converged = False
            self.allAngularDiffs = []
            
            self._processSamples(stationary_data, stationary_timestamps, "ConvergenceTest")
            self.finalAngularDiffs.append(self.finalDiff)
            
            # if round(beta * 100) % 10 == 0:  # every 0.10 increment
            smoothed_diffs = ema_smooth(self.allAngularDiffs, alpha=0.1)
            self.allAngularDiffCollated.append(smoothed_diffs.copy())


            # > Test 3: Response during motion (shouldn't lag too much)
            # No resetting of filter, using stabilised state from previous test
            self.prevQuat = self.testQuat_WorldFrame.copy()
            self.lagScore = 0
            self._processSamples(motion_data, motion_timestamps, "LagTest") # Process motion data

            # > Test 4: Drift calculation
            self._reset_TestFilter()
            self.anglesY = []
            self._processSamples(stationary_data, stationary_timestamps, "DriftTest")

            self.anglesY = np.array(self.anglesY)
            drift = np.max(self.anglesY) - np.min(self.anglesY)
            
            self.BetaTuningResults.append({
                'beta': beta,
                'convergence_time': self.convergenceTime if self.converged else 999,
                'stability': stability,
                'lag_score': self.lagScore,
                'drift': drift
            })

            self.pickDifs.append(np.array(self.pickDifsFrame))

        results = self.BetaTuningResults

        # Extract each feature
        convergence = np.array([r['convergence_time'] for r in results])
        stability = np.array([r['stability'] for r in results])
        lag = np.array([r['lag_score'] for r in results])
        drift = np.array([r['drift'] for r in results])

        # Min-max normalize
        conv_norm = (convergence - convergence.min()) / (convergence.max() - convergence.min())
        stab_norm = (stability - stability.min()) / (stability.max() - stability.min())
        lag_norm = 1.0 - ((lag - lag.min()) / (lag.max() - lag.min()))
        drift_norm = (drift - drift.min()) / (drift.max() - drift.min())

        # Store back in results
        for i, r in enumerate(results):
            r['convergence_time_norm'] = conv_norm[i]
            r['stability_norm'] = stab_norm[i]
            r['lag_score_norm'] = lag_norm[i]
            r['drift_norm'] = drift_norm[i]
        
        # > Analyze results
        for r in results:
            # > Combined score (tune weights based on priority)
            r['score'] = (
                0.3 * (r['convergence_time_norm']) +    
                0.4 * (r['stability_norm']) +          
                0.1 * (r['lag_score_norm']) +         
                0.2 * (r['drift_norm'])                
            )

            if self.debug:
                print(f"Beta: {r['beta']:.3f} | Convergence: {r['convergence_time']:.1f} | Stability: {r['stability']:.6f} | Lag Score: {r['lag_score']:.3f} | Drift: {r['drift']:.3f} | Combined Score: {r['score']:.3f}")

        best = min(self.BetaTuningResults, key=lambda x: x['score'])
        print(f"Optimal Beta: {best['beta']} with score: {best['score']}")
        return best['beta']
    
    def plotFinalAngularDiffs(self):
        plt.figure(figsize=(10, 6))
        betas = np.array([r['beta'] for r in self.BetaTuningResults])
        angular_diffs = np.array(self.finalAngularDiffs)
        penultimate_diffs = np.array(self.penultimateAngularDiffs)
        penpenultimate_diffs = np.array(self.penpenultimateAngularDiffs)

        plt.plot(betas, angular_diffs, marker='o', linestyle='-', color='b', label='Final Angular Diffs')
        plt.plot(betas, penultimate_diffs, marker='o', linestyle='-', color='r', label='Penultimate Angular Diffs')
        plt.plot(betas, penpenultimate_diffs, marker='o', linestyle='-', color='g', label='Penpenultimate Angular Diffs')
        plt.title('Angular Differences vs Beta')
        plt.xlabel('Beta')
        plt.ylabel('Angular Difference (degrees)')
        plt.grid(True)
        plt.legend()
        plt.show()

    def plotAngularDifsPerBeta(self):
        """
        Plots a list of lists against an x-axis.
        Each inner list corresponds to one x value and contains y-values to plot.
        """
        # data = np.array(self.pickDifs)
        data = np.array(self.allAngularDiffCollated)
        finalDifs = np.array(self.finalAngularDiffs)
        x_values = np.array([r['beta'] for r in self.BetaTuningResults])

        for i in range(data.shape[1]):  # iterate through each column (series)
            plt.plot(x_values, data[:, i], label=f'Series {i+1}')

        plt.plot(x_values, finalDifs, label='Final Diffs', linestyle='--', color='k', linewidth=2)

        plt.xlabel('Beta')
        plt.ylabel('Angular Difference (degrees)')
        plt.legend()
        plt.grid(True)
        plt.show()

    def plotAngularDifsPerSample(self, beta_indices=None):
        """
        Plots angular differences per sample for selected beta values.
        If beta_indices is None, plots all betas.
        """
        data = np.array(self.allAngularDiffCollated)
        x_values = np.arange(data.shape[1])  # Sample indices

        if beta_indices is None:
            beta_indices = range(data.shape[0])  # all betas

        for i in beta_indices:
            beta_val = 0.01 + i * 0.01  # or store actual beta values
            plt.plot(x_values, data[i, :], label=f'Beta {beta_val:.2f}')

        plt.xlabel('Sample Index')
        plt.ylabel('Angular Difference (degrees)')
        plt.legend()
        plt.grid(True)
        plt.show()

    def _plotBetaTuning(self, results):
        """
        Plot convergence time, stability, lag score vs beta, and stationary drift vs zeta
        in a 2x2 subplot layout. Optionally add vertical line at beta_target.
        """
        beta_target = self.madgBeta

        betas = np.array([r['beta'] for r in results])
        convergence = np.array([r['convergence_time'] for r in results])
        stability = np.array([r['stability'] for r in results])
        lag = np.array([r['lag_score'] for r in results])
        drifts = np.array([r['drift'] for r in results])

        plt.figure(figsize=(12, 8))

        def add_vline_and_callout(ax, ydata, label):
            if beta_target is not None:
                # Find closest index to beta_target
                idx = (np.abs(betas - beta_target)).argmin()
                yval = ydata[idx]
                ax.axvline(beta_target, color='k', linestyle='--', linewidth=1.5)
                ax.annotate(f'{yval:.3f}', xy=(beta_target, yval),
                            xytext=(5, 5), textcoords='offset points',
                            color='k', fontsize=9,
                            bbox=dict(boxstyle="round,pad=0.3", facecolor='white', alpha=0.5))

        # Convergence Time
        ax1 = plt.subplot(2, 2, 1)
        ax1.plot(betas, convergence, color='b', linewidth=2)
        ax1.set_title('Convergence Time vs Beta')
        ax1.set_xlabel('Beta')
        ax1.set_ylabel('Convergence Time (samples)')
        ax1.grid(True)
        plt.text(
            0.95, 0.95,
            "Time to converge within 1° of reference\nLower is faster",
            transform=ax1.transAxes,
            fontsize=9,
            verticalalignment='top',
            horizontalalignment='right',
            bbox=dict(boxstyle="round,pad=0.3", facecolor='white', alpha=0.5)
        )
        add_vline_and_callout(ax1, convergence, 'Convergence')

        # Stability
        ax2 = plt.subplot(2, 2, 2)
        ax2.plot(betas, stability, color='g', linewidth=2)
        ax2.set_title('Stability (Quaternion Variance) vs Beta')
        ax2.set_xlabel('Beta')
        ax2.set_ylabel('Variance (unitless)')
        ax2.grid(True)
        plt.text(
            0.95, 0.95,
            "Variance of quaternion during stationary test\nLower is more stable",
            transform=ax2.transAxes,
            fontsize=9,
            verticalalignment='top',
            horizontalalignment='right',
            bbox=dict(boxstyle="round,pad=0.3", facecolor='white', alpha=0.5)
        )
        add_vline_and_callout(ax2, stability, 'Stability')

        # Lag Score
        ax3 = plt.subplot(2, 2, 3)
        ax3.plot(betas, lag, color='r', linewidth=2)
        ax3.set_title('Lag Score vs Beta')
        ax3.set_xlabel('Beta')
        ax3.set_ylabel('Lag Score (rad)')
        ax3.grid(True)
        plt.text(
            0.95, 0.95,
            "Difference between expected and actual rotation\nLower is less lag",
            transform=ax3.transAxes,
            fontsize=9,
            verticalalignment='top',
            horizontalalignment='right',
            bbox=dict(boxstyle="round,pad=0.3", facecolor='white', alpha=0.5)
        )
        add_vline_and_callout(ax3, lag, 'Lag')

        # Zeta Drift
        ax4 = plt.subplot(2, 2, 4)
        ax4.plot(betas, drifts, color='m', linewidth=2)
        ax4.set_title('Stationary Drift vs Beta')
        ax4.set_xlabel('Beta')
        ax4.set_ylabel('Drift (deg)')
        ax4.grid(True)
        plt.text(
            0.95, 0.95,
            "Maximum rotation during stationary test\nLower is less drift",
            transform=ax4.transAxes,
            fontsize=9,
            verticalalignment='top',
            horizontalalignment='right',
            bbox=dict(boxstyle="round,pad=0.3", facecolor='white', alpha=0.5)
        )
        add_vline_and_callout(ax4, drifts, 'Drift')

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

# endregion

# region SENSOR PROCESSING
    # -------------------------------------------------------
    # ------------------ SENSOR PROCESSING ------------------
    # -------------------------------------------------------
    # * Update Madgwick filters with new sensor data.
        # | Unwraps incoming data packets and updates filters for palm and fingers.
    def _process_packet(self, frame, runtype="Normal"):
        try:
            P, fingers = self._unwrap_packet(frame)
            if np.any(np.isnan(P)) or np.all(P == 0):
                if self.debug:
                    print("Invalid palm data")
                return

            if not self.calibrated:
                self._update_TestFilter(P, runtype)
            else:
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

# endregion

# region QUATERNION UPDATES
    # --------------------------------------------------------
    # ------------------ QUATERNION UPDATES ------------------
    # --------------------------------------------------------
    # * Convert quaternions from SciPy [x,y,z,w] to Madgwick [w,x,y,z] format.
        # | For use in Madgwick filter updates.
    def _scipy_to_madgwick(self):
        """Convert quaternions from SciPy [x,y,z,w] to Madgwick [w,x,y,z] format."""
        self.palmQuat_WorldFrame = np.array([
            self.palmQuat_WorldFrame[3],  # w
            self.palmQuat_WorldFrame[0],  # x
            self.palmQuat_WorldFrame[1],  # y
            self.palmQuat_WorldFrame[2],  # z
        ])
        
        # > Normalize palm quaternion
        self.palmQuat_WorldFrame = self.palmQuat_WorldFrame / np.linalg.norm(self.palmQuat_WorldFrame)

        
        for i in range(5):
            self.fingerQuats_WorldFrame[i] = np.array([
                self.fingerQuats_WorldFrame[i][3],  # w
                self.fingerQuats_WorldFrame[i][0],  # x
                self.fingerQuats_WorldFrame[i][1],  # y
                self.fingerQuats_WorldFrame[i][2],  # z
            ])

    # * Convert quaternions from Madgwick [w,x,y,z] to SciPy [x,y,z,w] format.
        # | For use in quaternion computations.
    def _madgwick_to_scipy(self):
        """Convert quaternions from Madgwick [w,x,y,z] to SciPy [x,y,z,w] format."""
        # Normalize and reorder palm quaternion
        new_palm = np.array([
            self.palmQuat_WorldFrame[1],  # x
            self.palmQuat_WorldFrame[2],  # y
            self.palmQuat_WorldFrame[3],  # z
            self.palmQuat_WorldFrame[0],  # w
        ], dtype=np.float64)

        # normalize
        new_palm = new_palm / (np.linalg.norm(new_palm) + 1e-12)

        # enforce quaternion sign continuity to avoid instant 180° flips in Euler angles
        if getattr(self, '_prev_palm_quat', None) is not None:
            if np.dot(self._prev_palm_quat, new_palm) < 0:
                new_palm = -new_palm

        self.palmQuat_WorldFrame = new_palm
        self._prev_palm_quat = self.palmQuat_WorldFrame.copy()

        # Normalize and reorder finger quaternions with continuity
        for i in range(5):
            fq = np.array(self.fingerQuats_WorldFrame[i], dtype=np.float64)
            fq = fq / (np.linalg.norm(fq) + 1e-12)
            fq_scipy = np.array([fq[1], fq[2], fq[3], fq[0]], dtype=np.float64)

            prev_fq = None
            if len(self._prev_finger_quats) > i:
                prev_fq = self._prev_finger_quats[i]

            if prev_fq is not None and np.dot(prev_fq, fq_scipy) < 0:
                fq_scipy = -fq_scipy

            self.fingerQuats_WorldFrame[i] = fq_scipy
            self._prev_finger_quats[i] = fq_scipy.copy()

    # * Test filter to be used in beta tuning routines.
    def _update_TestFilter(self, palmRaw, runtype):
        # > Convert to Madgwick format [w,x,y,z]
        self._scipy_to_madgwick()
        
        # > Update palm filter
        acc, gyr, mag = palmRaw[:3], palmRaw[3:6], palmRaw[6:9]
        if np.linalg.norm(mag) < 0.1 or np.linalg.norm(mag) > 2:
            self.testQuat_WorldFrame = self.madgwickTest.updateIMU(
                self.testQuat_WorldFrame, gyr, acc
            )
        else:
            self.testQuat_WorldFrame = self.madgwickTest.updateMARG(
                self.testQuat_WorldFrame, gyr, acc, mag
            )
        
        # > Convert back to SciPy format [x,y,z,w]
        self._madgwick_to_scipy()

        # > Run test routines
        if runtype == "StabilityTest":
            self.stabilityQuaternions.append(self.testQuat_WorldFrame.copy())

        if runtype == "ConvergenceTest":
            # Compute angular difference to final reference quaternion
            dot_product = np.clip(np.dot(self.testQuat_WorldFrame, self.finalQuat), -1, 1)
            angular_diff_rad = 2 * np.arccos(np.abs(dot_product))
            angular_diff_deg = np.rad2deg(angular_diff_rad)

            if round(self.testCounter%50) == 0:
                self.pickDifsFrame.append(angular_diff_deg)

            self.allAngularDiffs.append(angular_diff_deg)
                
            self.finalDiff = angular_diff_deg

            # Add to rolling window
            self.angularDiffHistory.append(angular_diff_deg)
            settling_window = 5  # number of consecutive samples to check
            tolerance = 20.0       # degrees

            if len(self.angularDiffHistory) > settling_window:
                self.angularDiffHistory.pop(0)

            # Check if all samples in the window are within tolerance
            if len(self.angularDiffHistory) == settling_window and all(
                diff < tolerance for diff in self.angularDiffHistory
            ):
                # Convergence time relative to start
                self.convergenceTime = self.testCounter
                self.converged = True

            self.testCounter += 1

        if runtype == "LagTest":
            # Measures how much consecutive quaternions change during motion
            dot_product = np.abs(np.dot(self.prevQuat, self.testQuat_WorldFrame))
            quat_change = 1.0 - dot_product  # 0 = no change, 1 = 180° change
            
            # Higher change during motion = good responsiveness
            # Lower values = more lag
            self.lagScore += 1.0 - quat_change
            
            self.prevQuat = self.testQuat_WorldFrame.copy()

        if runtype == "DriftTest":
            rot = R.from_quat(self.testQuat_WorldFrame)
            euler = rot.as_euler('YZX', degrees=True)
            self.anglesY.append(euler[0])
            

    # * Re-initialise filters for use in beta tuning routines.
    def _reset_TestFilter(self):
        self.madgwickTest = Madgwick(beta=self.betaTest, dt=1/100)
        self.testQuat_WorldFrame = np.array([0.0, 0.0, 0.0, 1.0])  # Identity quaternion

    # * Update Madgwick filters with new sensor data and update all quaternions.
    def _update_madgwick(self, palmRaw, fingersRaw):
        # > Convert to Madgwick format [w,x,y,z]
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
                self.palmQuat_WorldFrame, gyr, acc, mag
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
        
        # > Update all quaternions to be in calibrated frame
        self.currentSimWorldQuats.append(self.palmQuat_WorldFrame.copy())
        self._update_all_quats()

    # * Update current palm quaternion to calibrated frame.
    def _updatePalm(self):
        if self.calibrated:
            self.palmQuat_CalibratedFrame = self._makeRelative(self.palmQuat_WorldFrame)
            self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame) 
            self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()
            self.currentSimCalibQuats.append(self.palmQuat_CalibratedFrame.copy())
        else:
            self.palmQuat_CalibratedFrame = self.palmQuat_WorldFrame.copy()
            self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame)
            self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()

    # * Update finger quaternions to calibrated frame.
    # todo Check validity of this function
    def _updateFingers(self):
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

    # * Update all quaternions to calibrated frame.
    def _update_all_quats(self):
        self._updatePalm()
        self._updateFingers()

# endregion

# region QUATERNION MATH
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
    # todo Verify correctness
    def _quat_rel(self, q_from, q_to):
        q_from = R.from_quat(q_from)
        q_to   = R.from_quat(q_to)
        
        q_rel = q_to * q_from.inv()
        angle = q_rel.magnitude()  # radians

        if angle < 1e-8:
            axis = np.array([0.0, 0.0, 0.0, 1.0])  # arbitrary axis for near-zero rotation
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
    
# endregion

# region EULER CONVERSION
    # --------------------------------------------------------
    # ------------------- EULER CONVERSION -------------------
    # --------------------------------------------------------
    # * Convert Madgwick quaternions to Euler angles with smoothing and deadband.
    def _madg_to_euler(self):
        eulers = [None] * 6
        try:
            # > Compute palm Euler angles
            eulers[0] = self.palmQuat_CalibratedFrame_RotObj.as_euler('YZX', degrees=False) # YZX from URDF axis definitions - rot about Y, then Z, then X

            # > Compute finger Euler angles relative to palm
            for i in range(5):
                rel_rot = self.palmQuat_CalibratedFrame_RotObj.inv() * self.fingerQuats_CalibratedFrame_RotObj[i] # todo Check if this is correct
                eulers[i + 1] = rel_rot.as_euler('YZX', degrees=False) # todo Check axis order

            # > Apply smoothing and deadband
            self._smooth_euler(eulers)

        except Exception as e:
            if self.debug:
                print(f"Error computing Euler: {e}")
            self.euler = [np.zeros(3)] * 6

        return self.euler

    # * Apply smoothing and deadband to Euler angles.
    # todo Check correctness
    def _smooth_euler(self, eulers, alpha=0.5):
        alpha = 0.2          # smoothing factor
        deadband = np.deg2rad(0.5)  # deadband now in radians

        # Smooth all angles
        for i in range(6):
            if self.euler[i] is None:
                self.euler[i] = eulers[i]
            else:
                # Prevent wraparound at ±π
                diff = np.abs(eulers[i] - self.euler[i])
                wrap_idx = diff > np.pi
                eulers[i][wrap_idx] -= np.sign(eulers[i][wrap_idx]) * 2 * np.pi

                # Apply smoothing (lowpass filter)
                smoothed = alpha * np.array(eulers[i]) + (1 - alpha) * np.array(self.euler[i])

                # Apply deadband: ignore tiny changes
                delta = np.abs(smoothed - self.euler[i])
                smoothed[delta < deadband] = self.euler[i][delta < deadband]

                self.euler[i] = smoothed


# endregion

# region JOINT MAPPING 
    # -------------------------------------------------------
    # -------------------- JOINT MAPPING --------------------
    # -------------------------------------------------------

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

    # > Use current palm orientation to compute palm joint angles.
    def _palm_to_joint_angles(self, alpha=0.3):

        if not self.calibrated:
            return {39: 0.0, 40: 0.0}

        # | URDF joint rotation axes: Rotation ≈ +Y; Flexion ≈ –Z
        palm_rot, palm_flex, _ = self.eulerAngles[0]  # YZX → Y, Z, X order

        # > Deadband
        if abs(palm_rot) < 2/180 * np.pi: palm_rot = 0.0
        if abs(palm_flex) < 2/180 * np.pi: palm_flex = 0.0

        scale_factor = 1 # Adjust sensitivity if needed

        # > Convert to radians and apply sign for flexion
        rot_angle = np.clip(-(palm_rot) * scale_factor, -3.14159, 1.5708)
        flex_angle = np.clip(-(palm_flex) * scale_factor, -1.570796, 1.570796)

        # --- Apply lightweight temporal smoothing and rate-limiting to avoid large instantaneous jumps ---
        # Use previous output (self._prev_rot_angle) to preserve continuity and limit per-frame change.
        prev = getattr(self, '_prev_rot_angle', None)
        # max allowed angular velocity (deg/s) before clamping (tunable)
        max_deg_per_sec = 180.0
        # per-frame maximum change (radians)
        max_delta = np.deg2rad(max_deg_per_sec) / max(1.0, float(self.sample_rate))

        if prev is None:
            smoothed = rot_angle
        else:
            # clamp instantaneous delta
            delta = rot_angle - prev
            if delta > max_delta:
                rot_angle = prev + max_delta
            elif delta < -max_delta:
                rot_angle = prev - max_delta

            # exponential smoothing (keep reasonably responsive)
            alpha_s = 0.7
            smoothed = alpha_s * rot_angle + (1.0 - alpha_s) * prev

        # store for next frame
        self._prev_rot_angle = smoothed

        # use smoothed angle for output
        rot_angle = smoothed

        if self.debug:
            print("Rotation angle (degrees):", np.degrees(palm_rot), "->", np.degrees(rot_angle))
            # print("Flexion angle (degrees):", palm_flex, "->", np.degrees(flex_angle))

        self.currentSimRotAngles.append(rot_angle)
        # self.currentSimFlexAngles.append(flex_angle)

        # return {39: rot_angle, 40: flex_angle}
        return {39: rot_angle}
        # return {40: flex_angle}
    
    # > Use current finger orientations to compute finger joint angles.
    # todo Verify correctness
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

    # * Main entry point: converts raw sensor frame to URDF joint angles.
    def frame_to_joint_angles(self, frame):
        """
        Main entry point: converts raw sensor frame to URDF joint angles.
        
        Args:
            frame: raw sensor data array
        
        Returns:
            dict: {joint_id: angle_in_radians} for all joints
        """
        # > Process sensor data and update quaternions
        self._process_packet(frame)
        
        # > Compute Euler angles from Madgwick quaternions
        self.eulerAngles = self._madg_to_euler()
        
        if not self.calibrated:
            return self._fallback_joint_mapping()

        # > Compute joint angles
        palm_angles = self._palm_to_joint_angles(alpha=0.3)
        # finger_angles = self._finger_to_joint_angles()

        # > Combine all joints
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

    # * Fallback joint mapping before calibration.
    def _fallback_joint_mapping(self):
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

    # todo Change this to smooth individual angles, for use with palm and fingers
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
    
    #endregion

# region STATUS & UTILITIES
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

    # * Reset Madgwick filters to identity.
    def _reset_filters(self):
        # if not self.calibrated:
        #     self.madgBeta = 0.1
        #     self.madgZeta = 0.01
        # else:
        #     self.madgBeta = 0.033
        #     self.madgZeta = 0.003
        
        # Reset palm filter
        self.madgwickPalm = Madgwick(beta = self.madgBeta, frequency=self.sample_rate)
        self.palmQuat_WorldFrame = np.array([0.0, 0.0, 0.0, 1.0])  # [x,y,z,w] identity
        
        # Reset finger filters
        self.madgwickFingers = [Madgwick(beta = self.madgBeta, frequency=self.sample_rate) for _ in range(5)]
        self.fingerQuats_WorldFrame = [np.array([0.0, 0.0, 0.0, 1.0]) for _ in range(5)]
        
        # if self.debug:
        #     print("Filters reset to identity")

    # * Dynamically update sample rate for Madgwick filters.
    def update_sample_rate(self, new_rate):
        """Update the sample rate for all Madgwick filters."""
        self.sample_rate = new_rate
        
        # > Update palm sample rate
        self.madgwickPalm.frequency = new_rate
        
        # > Update finger sample rates
        for filter in self.madgwickFingers:
            filter.frequency = new_rate

    def append_arrays_to_csv(self, filename, *arrays):
        if len(arrays) == 0:
            raise ValueError("At least one array is required.")
        if len(arrays) > 10:
            raise ValueError("Maximum of 10 arrays allowed.")

        length = len(arrays[0])
        if not all(len(a) == length for a in arrays):
            raise ValueError("All arrays must have the same length.")

        # Convert arrays to string-formatted columns
        new_cols = []
        for a in arrays:
            col = []
            for val in a:
                if np.ndim(val) > 0:
                    col.append("[" + " ".join(map(str, np.ravel(val))) + "]")
                else:
                    col.append(str(val))
            new_cols.append(col)

        # If file exists, load and append columns
        if os.path.exists(filename):
            with open(filename, "r") as f:
                reader = csv.reader(f)
                rows = list(reader)

            if len(rows) != length:
                raise ValueError("New data must have the same number of rows as existing file.")

            for i in range(length):
                rows[i].extend([col[i] for col in new_cols])
        else:
            # Create new rows
            rows = [[col[i] for col in new_cols] for i in range(length)]

        # Write updated data back
        with open(filename, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerows(rows)

    def csv_to_arrays(self, filename):
        arrays = []

        with open(filename, "r") as f:
            reader = csv.reader(f)
            rows = list(reader)

        # Transpose rows to get columns
        cols = list(zip(*rows))

        for col in cols:
            parsed = []
            for cell in col:
                cell = cell.strip()
                if cell.startswith("[") and cell.endswith("]"):
                    # Parse vector form like [x y z w]
                    nums = re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", cell)
                    parsed.append(np.array(nums, dtype=float))
                else:
                    parsed.append(float(cell))
            arrays.append(np.array(parsed, dtype=object))

        return arrays

    # arrays = csv_to_arrays("output.csv")
    # a, b = arrays  # unpack if known number of columns

    # a = np.array([1, 2, 3])
    # b = np.array([[4, 5], [6, 7], [8, 9]])

    # self.append_arrays_to_csv("output.csv", a)
    # self.append_arrays_to_csv("output.csv", b)

    def append_sim_data(self, filename):
        self.append_arrays_to_csv(
            filename,
            np.array(self.currentSimWorldQuats),
            np.array(self.currentSimCalibQuats),
            np.array(self.currentSimRotAngles),
            # np.array(self.currentSimFlexAngles)
        )

    def smooth_angular_diffs(self, allAngularDiffCollated, alpha=0.1):
        """
        Smooth angular differences using exponential moving average (EMA).
        
        Parameters:
            allAngularDiffCollated: list of lists, each inner list = angular differences for one beta
            alpha: smoothing factor, 0 < alpha <= 1
                smaller alpha = more smoothing, larger alpha = more responsive
                
        Returns:
            smoothed_data: np.array of same shape as input
        """
        allAngularDiffCollated = np.array(allAngularDiffCollated)
        smoothed_data = np.zeros_like(allAngularDiffCollated)
        
        for i in range(allAngularDiffCollated.shape[0]):  # iterate over betas
            series = allAngularDiffCollated[i]
            ema = np.zeros_like(series)
            ema[0] = series[0]  # initialize first value
            for t in range(1, len(series)):
                ema[t] = alpha * series[t] + (1 - alpha) * ema[t-1]
            smoothed_data[i] = ema
        
        return smoothed_data

# endregion
