import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation as R
import matplotlib.pyplot as plt
import csv
import re
import os
import datetime
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, RadioButtons, Button
from scipy.signal import savgol_filter, medfilt
from scipy import ndimage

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
        self.madgBeta = 0.85  # Madgwick filter gain
        
        # === SMOOTHING PARAMETERS ===
        self.quatAlpha = 0.98      # Smoothing alpha (EMA factor)
        self.quatSmoothingMethod = 'savgol'  # Smoothing method ('ema', 'kalman', 'savgol', 'gaussian', 'median')
        
        # === RAW SENSOR SMOOTHING PARAMETERS ===
        self.accelAlpha = 0.98       # Accelerometer smoothing alpha
        self.gyroAlpha = 0.98        # Gyroscope smoothing alpha  
        self.magAlpha = 0.98         # Magnetometer smoothing alpha
        self.rawSmoothingMethod = 'savgol'  # Raw sensor smoothing method
        
        # === LIVE SMOOTHING STATE ===
        self._live_smoothing_initialized = False  # Will be set to True by _initLiveSmoothing()

        # === FILTERS ===
        self.madgwickPalm = Madgwick(beta=self.madgBeta, frequency=sample_rate)

        # === STATE VARIABLES ===
        self.euler = [np.zeros(3) for _ in range(6)]
        self.smoothedEulers = np.zeros(3)

        # > Anchor quaternions from calibration (Does not change after calibration)
        self.palmQuat_Calibrated = np.array([0, 0, 0, 1], dtype=np.float64)
        self.palmQuat_Calibrated_RotObj = R.from_quat(self.palmQuat_Calibrated)
        self.palmQuat_Calibrated_RotObj_inv = self.palmQuat_Calibrated_RotObj.inv()

        # > Current incoming palm quaternion
        self.palmQuat_WorldFrame = np.array([0, 0, 0, 1], dtype=np.float64)

        # > Previous quaternions for continuity checks (avoid sign-flip jumps)
        self._prev_palm_quat = None
        self._prev_calib_quat = None  # For calibrated frame continuity
        self._prev_finger_quats = [None] * 5
        
        # > Previous output rot angle for rate-limiting / smoothing
        self._prev_rot_angle = None

        # > Updated current palm quaternion into calibrated frame
        self.palmQuat_CalibratedFrame = np.array([0, 0, 0, 1], dtype=np.float64)
        self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame)
        self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()

        # === CALIBRATION ===
        self.calibrated = False
        self.firstRun = True
        self.firstRunTest = True
        self.Plotting = False

        # todo Add third calibration routine just for thumb movements
        self.fingerQuats_Thumb_Splay= np.array([0, 0, 0, 1], dtype=np.float64)
        self.fingerQuats_Thumb_Rotated = np.array([0, 0, 0, 1], dtype=np.float64)

        # === RECORDING DATA ===
        self.smoothedEulersList = []
        self.unsmoothedEulersList = []
        self.smoothedFrameList = []
        self.unsmoothedFrameList = []

# region CALIBRATION
    # -------------------------------------------------------
    # --------------------- CALIBRATION ---------------------
    # -------------------------------------------------------
    # * Calibrate splay and fist positions, with flip correction, to compute max finger angles and twist axes.
    def calibrate(self, flatSamples, flatTimes,
                  rightSamples, rightTimes,
                  leftSamples, leftTimes,
                  upsideDownSamples, upsideDownTimes):
        """
        Calibrate the hand using collected samples for different positions.
        Updates internal calibration state.
        """

        self._resetAllSmoothing()

        # === EXTRACT ACCEL DATA ===
        # > Extract average accelerometer data for palm and fingers for flip detection in fingers and palm
        self.palmAcc_Flat, self.fingerAcc_Flat = self._extract_accel(flatSamples) 
        self.palmAcc_Right, self.fingerAcc_Right = self._extract_accel(rightSamples)
        self.palmAcc_Left, self.fingerAcc_Left = self._extract_accel(leftSamples)
        self.palmAcc_UpsideDown, self.fingerAcc_UpsideDown = self._extract_accel(upsideDownSamples)
        
        # self.calibrationBetaTuningLive(flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes)

        # === SET FILTER PARAMETERS FOR LIVE RUNNING ===
        self.madgBeta = 0.85

        # === SET EULER SMOOTHING PARAMETERS FOR CALIBRATION ===
        self.quatSmoothingMethod = 'savgol'
        self.quatAlpha = 0.98

        # === SET RAW SENSOR SMOOTHING PARAMETERS FOR LIVE RUNNING ===
        self.rawSmoothingMethod = 'savgol'
        self.accelAlpha = 0.98
        self.magAlpha = 0.98
        self.gyroAlpha = 0.98

        self._runCalibrations(flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes)
        
        # === RESET EULER SMOOTHING PARAMETERS FOR LIVE RUNNING ===
        self.quatAlpha = 0.98
        self._reset_filters()
        self.resetAllSmoothing()

    def setAnchors(self):
        # Set anchor points for the hand model based on calibrated positions
        self.palmQuat_Calibrated = self.palmQuatFlat_WorldFrame.copy()
        self.palmQuat_Calibrated_RotObj = R.from_quat(self.palmQuat_Calibrated)
        self.palmQuat_Calibrated_RotObj_inv = self.palmQuat_Calibrated_RotObj.inv()
    
    def _runCalibrations(self, flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes):

        # === FLAT HAND ===
        # > Record quaternions for flat position in world frame
        self._reset_filters()
        self._processSamples(flatSamples, flatTimes)
        self.copyQuats("Flat")

        # === RIGHT TILT ===
        # > Record quaternions for right tilt position in world frame
        self._reset_filters()
        self._processSamples(rightSamples, rightTimes)
        self.copyQuats("Right")

        # === LEFT TILT ===
        # > Record quaternions for left tilt position in world frame
        self._reset_filters()
        self._processSamples(leftSamples, leftTimes)
        self.copyQuats("Left")

        # === UPSIDE DOWN ===
        # > Record quaternions for upside down position in world frame
        self._reset_filters()
        self._processSamples(upsideDownSamples, upsideDownTimes)
        self.copyQuats("UpsideDown")

        self.setAnchors()
        
        # Recompute calibrated frame quaternions now that anchors are set
        self.palmQuatRight_CalibratedFrame = self._toCalibratedFrame(self.palmQuatRight_WorldFrame)
        self.palmQuatLeft_CalibratedFrame = self._toCalibratedFrame(self.palmQuatLeft_WorldFrame)
        self.palmQuatUpsideDown_CalibratedFrame = self._toCalibratedFrame(self.palmQuatUpsideDown_WorldFrame)
        
        # Compute and store calibration angles for plotting
        try:
            self.anglesRight, self.anglesLeft, self.anglesUpsideDown = self._computeAngles()
        except Exception as e:
            if self.debug:
                print(f"Warning: Could not compute calibration angles: {e}")
            self.anglesRight = np.zeros(3)
            self.anglesLeft = np.zeros(3) 
            self.anglesUpsideDown = np.zeros(3)
        
        self.smoothedFrameList = []
        self.unsmoothedFrameList = []
        self.smoothedEulersList = []
        self.unsmoothedEulersList = []

        self.calibrated = True
        
        # Save calibration data to CSV for later plotting
        if not self.Plotting:
            self._saveCalibrationDataToCSV("quat_plot.csv")

    def plotCalibrationFromFile(self, csv_filename="quat_plot.csv"):
        """
        Convenience method to plot calibration data from a previously saved CSV file.
        
        Args:
            csv_filename (str): Path to the CSV file containing calibration data.
                              Defaults to "quat_plot.csv".
        
        Example usage:
            # After calibration, the data is automatically saved to quat_plot.csv
            hand.calibrate(...)  # This saves quat_plot.csv
            
            # Later, you can plot without needing the original calibration:
            hand.plotCalibrationFromFile()  # Uses quat_plot.csv
            hand.plotCalibrationFromFile("my_custom_calibration.csv")
        """
        self.plotCalibrationData(csv_filename)
        
    def saveCalibrationData(self, filename="quat_plot.csv"):
        """
        Manually save current calibration data to a CSV file.
        
        Args:
            filename (str): Name of the CSV file to create.
            
        Note: This is automatically called during calibration with "quat_plot.csv",
        but you can use this method to save with custom filenames.
        
        Example:
            hand.calibrate(...)  # Automatically saves to quat_plot.csv
            hand.saveCalibrationData("backup_calibration.csv")  # Manual save
        """
        if not self.calibrated:
            print("Error: Hand not calibrated. Cannot save calibration data.")
            return
        
        self._saveCalibrationDataToCSV(filename)

    def copyQuats(self, position_name):
        if position_name == "Flat":
            self.palmQuatFlat_WorldFrame = self.palmQuat_WorldFrame.copy()
        elif position_name == "Right":
            self.palmQuatRight_WorldFrame = self.palmQuat_WorldFrame.copy()
            # Calibrated frame quaternions will be computed after setAnchors()
        elif position_name == "Left":
            self.palmQuatLeft_WorldFrame = self.palmQuat_WorldFrame.copy()
            # Calibrated frame quaternions will be computed after setAnchors()
        elif position_name == "UpsideDown":
            self.palmQuatUpsideDown_WorldFrame = self.palmQuat_WorldFrame.copy()
            # Calibrated frame quaternions will be computed after setAnchors()

        self._reset_filters()

    def _printQuats(self):
        print("=== CALIBRATION QUATERNIONS (WORLD FRAME) ===")
        print(f"Flat Palm Quaternion (World Frame): {np.round(self.palmQuatFlat_WorldFrame, 4)}")
        print(f"Right Tilt Palm Quaternion (World Frame): {np.round(self.palmQuatRight_WorldFrame, 4)}")
        print(f"Left Tilt Palm Quaternion (World Frame): {np.round(self.palmQuatLeft_WorldFrame, 4)}")
        print(f"Upside Down Palm Quaternion (World Frame): {np.round(self.palmQuatUpsideDown_WorldFrame, 4)}")

        print("=== CALIBRATION QUATERNIONS (CALIBRATED FRAME) ===")
        print(f"Flat Palm Quaternion (Calibrated Frame): {np.round(self.palmQuatFlat_WorldFrame, 4)}")
        print(f"Right Tilt Palm Quaternion (Calibrated Frame): {np.round(self.palmQuatRight_CalibratedFrame, 4)}")
        print(f"Left Tilt Palm Quaternion (Calibrated Frame): {np.round(self.palmQuatLeft_CalibratedFrame, 4)}")
        print(f"Upside Down Palm Quaternion (Calibrated Frame): {np.round(self.palmQuatUpsideDown_CalibratedFrame, 4)}")

        # print("=== CALIBRATION ANGLES BETWEEN POSITIONS ===")
        # print(f"Right Tilt Angles (deg): {np.round(self.angles_right, 2)}")
        # print(f"Left Tilt Angles (deg): {np.round(self.angles_left, 2)}")
        # print(f"Upside Down Angles (deg): {np.round(self.angles_upside_down, 2)}")

    # * Convert a world frame quaternion to the calibrated frame.
    def _toCalibratedFrame(self, q_curr):
        rot_current = R.from_quat(q_curr)
        rot_new = self.palmQuat_Calibrated_RotObj_inv * rot_current
        return rot_new.as_quat()
    
    def _computeAngles(self):
        """Compute and print angles between calibration positions."""
        R_flat = R.from_quat(self.palmQuatFlat_WorldFrame)
        R_right = R.from_quat(self.palmQuatRight_WorldFrame)
        R_left = R.from_quat(self.palmQuatLeft_WorldFrame)
        R_upside_down = R.from_quat(self.palmQuatUpsideDown_WorldFrame)

        R_rel_right = R_flat.inv() * R_right
        R_rel_left = R_flat.inv() * R_left
        R_rel_upside_down = R_flat.inv() * R_upside_down

        angles_right = R_rel_right.as_euler('yzx', degrees=True)
        angles_left = R_rel_left.as_euler('yzx', degrees=True)
        angles_upside_down = R_rel_upside_down.as_euler('yzx', degrees=True)

        return angles_right, angles_left, angles_upside_down
    
    # * Process calibration samples with their corresponding timestamps.
        # | Takes in a list of samples and their timestamps, updates filters accordingly, 
        # | divides them into frames, and processes each individually. 
    def _processSamples(self, samples, timestamps, runtype="Normal"):
        
        if self.calibrated:
            # > Smooth raw sensor data before processing
            samples = self._smoothMotionData(samples)

        for i, frame in enumerate(samples):
            if i == 0:
                dt = 0.0
            else:
                dt = timestamps[i] - timestamps[i - 1]
                if dt <= 0:
                    continue  # skip invalid intervals

            # > Set filter dts before processing this sample
            self.madgwickPalm.Dt = dt

            # > Run filters on this frame
            self._processFrame(frame, runtype)
    
    def _extract_accel(self, samples):
        """Extract average accelerometer data for palm and fingers from samples."""
        palm_accels = []
        finger_accels = [[] for _ in range(5)]

        for frame in samples:
            P, fingers = self._unwrapFrame(frame)
            palm_accels.append(P[:3])
            for i in range(5):
                finger_accels[i].append(fingers[i][:3])

        return np.mean(np.array(palm_accels), axis=0), [np.mean(np.array(finger_accels[i]), axis=0) for i in range(5)]

    def getUnsmoothedEulers(self):
        return self.unsmoothedEulers
    
    def getSmoothedFrame(self):
        return self.smoothedFrame

    def getSmoothedEulers(self):
        return self.smoothedEulers
    
    def getUnsmoothedFrame(self):
        return self.unsmoothedFrame


# endregion

# region SENSOR PROCESSING
    # -------------------------------------------------------
    # ------------------ SENSOR PROCESSING ------------------
    # -------------------------------------------------------
    # * Update Madgwick filters with new sensor data.
        # | Unwraps incoming data packets and updates filters for palm and fingers.
    def _processFrame(self, frame, runtype="Normal"):
       
        self.unsmoothedFrame = np.array(frame)
        self.unsmoothedFrameList.append(self.unsmoothedFrame[:9])  # Store only palm data

        try:
            self.smoothedFrame = self._smoothRawData(self.unsmoothedFrame)
            P, fingers = self._unwrapFrame(self.smoothedFrame)
            self.smoothedFrameList.append(P)  # Store only palm data

            if np.any(np.isnan(P)) or np.all(P == 0):
                if self.debug:
                    print("Invalid palm data")
                return

            self._updateMadgwick(P, fingers)

        except Exception as e:
            if self.debug:
                print(f"Error processing frame: {e}")

    # Backwards-compatible wrapper for older scripts that call _process_packet
    def _process_packet(self, frame, runtype="Normal"):
        """Compatibility wrapper for older caller names."""
        return self._processFrame(frame, runtype)

    # * Split a single flattened data frame into palm and 5 finger arrays.
    def _unwrapFrame(self, frame):
        """
        Split a single flattened data frame into palm and 5 finger arrays.
        frame = [ax, ay, az, gx, gy, gz, mx, my, mz, f1_ax, f1_ay, f1_az, f1_gx, f1_gy, f1_gz, ..., f5_gz]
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
        
        P = frame[0:9]
        fingers = np.zeros((5, 6))
        # fingers = frame[9:].reshape(5, 6)

        return P, fingers

    # Backwards-compatible wrapper (some debug scripts use snake_case names)
    def _unwrap_packet(self, frame):
        """Compatibility wrapper for older caller names."""
        return self._unwrapFrame(frame)
    
    def _smoothRawData(self, frame):
        """
        Smooth a single incoming frame (1D array). For Savitzky-Golay we
        apply per-sensor alphas for accel/gyro/mag on the palm (first 9
        values) and leave remaining values (e.g. finger data) unchanged.
        """
        method = self.rawSmoothingMethod

        if method == 'ema':
            smoothedFrame = self._smoothWithEMA(frame)
        elif method == 'kalman':
            smoothedFrame = self._smoothWithKalman(frame)
        elif method == 'savgol':
            # If frame contains at least palm (9 values), split palm sensors
            frame = np.asarray(frame)
            if frame.size >= 9:
                palm = frame[:9]
                rest = frame[9:]

                accel = np.asarray(palm[0:3])
                gyro = np.asarray(palm[3:6])
                mag = np.asarray(palm[6:9])

                # Use per-sensor alphas for Savgol live smoothing buffers
                accel_s = self._smoothWithSavgol(accel, self.accelAlpha, data_type='raw_sensors')
                gyro_s = self._smoothWithSavgol(gyro, self.gyroAlpha, data_type='raw_sensors')
                mag_s = self._smoothWithSavgol(mag, self.magAlpha, data_type='raw_sensors')

                smoothed_palm = np.concatenate((accel_s, gyro_s, mag_s))
                # Reassemble full frame
                smoothedFrame = np.concatenate((smoothed_palm, rest))
            else:
                # Small frame - just apply scalar Savgol buffer
                smoothedFrame = self._smoothWithSavgol(frame, data_type='raw_sensors')
        elif method == 'gaussian':
            smoothedFrame = self._smoothWithGaussian(frame)
        elif method == 'median':
            smoothedFrame = self._smoothWithMedian(frame)
        else:
            raise ValueError(f"Unknown raw smoothing method: {self.rawSmoothingMethod}")

        return smoothedFrame

        
# endregion

# region QUATERNION UPDATES
    # --------------------------------------------------------
    # ------------------ QUATERNION UPDATES ------------------
    # --------------------------------------------------------
    # * Convert quaternions from SciPy [x,y,z,w] to Madgwick [w,x,y,z] format.
    # | For use in Madgwick filter updates.
    def _scipyToMadgwick(self):
        """Convert quaternions from SciPy [x,y,z,w] to Madgwick [w,x,y,z] format."""
        self.palmQuat_WorldFrame = np.array([
            self.palmQuat_WorldFrame[3],  # w
            self.palmQuat_WorldFrame[0],  # x
            self.palmQuat_WorldFrame[1],  # y
            self.palmQuat_WorldFrame[2],  # z
        ])
        
        # > Normalize palm quaternion
        self.palmQuat_WorldFrame = self.palmQuat_WorldFrame / np.linalg.norm(self.palmQuat_WorldFrame)

    # * Convert quaternions from Madgwick [w,x,y,z] to SciPy [x,y,z,w] format.
    # | For use in quaternion computations.
    def _madgwickToScipy(self):
        """Convert quaternions from Madgwick [w,x,y,z] to SciPy [x,y,z,w] format."""
        # Normalize and reorder palm quaternion
        self.palmQuat_WorldFrame = np.array([
            self.palmQuat_WorldFrame[1],  # x
            self.palmQuat_WorldFrame[2],  # y
            self.palmQuat_WorldFrame[3],  # z
            self.palmQuat_WorldFrame[0],  # w
        ], dtype=np.float64)

        self.palmQuat_WorldFrame = self.palmQuat_WorldFrame / np.linalg.norm(self.palmQuat_WorldFrame)

    # * Update Madgwick filters with new sensor data and update all quaternions.
    def _updateMadgwick(self, palmRaw, fingersRaw=None):
        # > Convert to Madgwick format [w,x,y,z]
        self._scipyToMadgwick()

        # > Update palm
        acc, gyr, mag = palmRaw[:3], palmRaw[3:6], palmRaw[6:9]
        self.palmQuat_WorldFrame = self.madgwickPalm.updateMARG(self.palmQuat_WorldFrame, gyr, acc, mag)
        
        # > Convert back to SciPy format [x,y,z,w]
        self._madgwickToScipy()

        # > Correct quaternion sign flips for continuity
        self._correctWorldFrameQuatSigns()
        
        # > Store beta test quaternions before calibrated frame update
        self.betaTestQuaternions.append(self.palmQuat_WorldFrame.copy())

        if self.calibrated:
            # > Update current palm quaternion to calibrated frame
            self._updatePalm()

            # > Compute Euler angles from Madgwick quaternions
            self._quatsToEulers()

    def _correctWorldFrameQuatSigns(self):
        """
        Correct quaternion sign flips to ensure continuity.
        Quaternions q and -q represent the same rotation, but can cause
        discontinuities in Euler angles. This function ensures the shortest
        path between consecutive quaternions.
        """
        q = np.asarray(self.palmQuat_WorldFrame, dtype=np.float64)

        # Ensure we have a 4-element quaternion
        if q.shape != (4,):
            return

        # Guard against zero-norm
        norm = np.linalg.norm(q)
        if norm < 1e-8:  # More robust check for near-zero quaternions
            return
        q = q / norm

        # Flip sign if dot with previous quaternion is negative
        # This ensures we take the shortest path on the quaternion manifold
        if self._prev_palm_quat is not None:
            dot_product = np.dot(q, self._prev_palm_quat)
            if dot_product < 0:
                q = -q
            elif abs(dot_product) < 0.1:  # Warn about near-orthogonal quaternions
                if self.debug:
                    print(f"Warning: Large quaternion jump detected (dot={dot_product:.3f})")

        # Store normalized (and possibly flipped) quaternion back
        self.palmQuat_WorldFrame = q
        self._prev_palm_quat = q.copy()

    def _correctCalibratedFrameQuatSigns(self):
        """
        Apply sign flip correction to calibrated frame quaternions as well.
        This should be called after _toCalibratedFrame() transformation.
        """
        if not hasattr(self, '_prev_calib_quat'):
            self._prev_calib_quat = None
            
        q = np.asarray(self.palmQuat_CalibratedFrame, dtype=np.float64)
        
        # Normalize
        norm = np.linalg.norm(q)
        if norm < 1e-8:
            return
        q = q / norm
        
        # Apply sign correction for calibrated frame
        if self._prev_calib_quat is not None:
            dot_product = np.dot(q, self._prev_calib_quat)
            if dot_product < 0:
                q = -q
                
        self.palmQuat_CalibratedFrame = q
        self._prev_calib_quat = q.copy()

    # * Update current palm quaternion to calibrated frame.
    def _updatePalm(self):
        if self.calibrated:
            # > Convert current palm quat to calibrated frame
            self.palmQuat_CalibratedFrame = self._toCalibratedFrame(self.palmQuat_WorldFrame)
            
            # > Apply sign correction for continuity
            self._correctCalibratedFrameQuatSigns()
            
            # > Update rotation objects
            self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame) 
            self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()
        else:
            self.palmQuat_CalibratedFrame = self.palmQuat_WorldFrame.copy()
            self.palmQuat_CalibratedFrame_RotObj = R.from_quat(self.palmQuat_CalibratedFrame)
            self.palmQuat_CalibratedFrame_RotObj_inv = self.palmQuat_CalibratedFrame_RotObj.inv()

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

# endregion

# region EULER CONVERSION
    # --------------------------------------------------------
    # ------------------- EULER CONVERSION -------------------
    # --------------------------------------------------------
    # * Convert Madgwick quaternions to Euler angles with smoothing and deadband.
    def _quatsToEulers(self):
        self.unsmoothedEulers = np.zeros((6, 3))  # 6 sets of Euler angles
        try:
            # > Compute palm Euler angles
            self.unsmoothedEulers[0] = self.palmQuat_CalibratedFrame_RotObj.as_euler('YZX', degrees=False) # YZX from URDF axis definitions - rot about Y, then Z, then X
            self.unsmoothedEulersList.append(self.unsmoothedEulers[0])
            # > Apply smoothing and deadband
            self._smoothEulers(self.unsmoothedEulers)
            # print(f"Palm Euler Angles (rad): {self.smoothedEulers[0]}")

        except Exception as e:
            if self.debug:
                print(f"Error computing Euler: {e}")
            self.euler = [np.zeros(3)] * 6

    # * Apply smoothing and deadband to Euler angles.
    # todo Check correctness
    def _smoothEulers(self, eulers):
        alpha = self.quatAlpha

        eulers = [np.unwrap(euler) for euler in eulers]  # unwrap to prevent 180 jumps

        if self.quatSmoothingMethod == 'ema':
            self.smoothedEulers = self._smoothWithEMA(eulers, alpha)
        elif self.quatSmoothingMethod == 'kalman':
            self.smoothedEulers = self._smoothWithKalman(eulers)
        elif self.quatSmoothingMethod == 'savgol':
            self.smoothedEulers = self._smoothWithSavgol(eulers)
        elif self.quatSmoothingMethod == 'gaussian':
            self.smoothedEulers = self._smoothWithGaussian(eulers)
        elif self.quatSmoothingMethod == 'median':
            self.smoothedEulers = self._smoothWithMedian(eulers)

        # Only append palm Euler angles (index 0) for consistency with unsmoothed data
        if len(self.smoothedEulers.shape) == 2:
            self.smoothedEulersList.append(self.smoothedEulers[0])  # Palm angles only
        else:
            self.smoothedEulersList.append(self.smoothedEulers)  # Already 1D palm angles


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
    def _computePalmJointAngles(self, alpha=0.3):

        if not self.calibrated:
            return {39: 0.0, 40: 0.0}

        # | URDF joint rotation axes: Rotation ≈ +Y; Flexion ≈ –Z
        palm_rot, palm_flex, _ = self.smoothedEulers[0]  # YZX → Y, Z, X order

        # > Deadband
        if abs(palm_rot) < 2/180 * np.pi: palm_rot = 0.0
        if abs(palm_flex) < 2/180 * np.pi: palm_flex = 0.0

        scale_factor = 1 # Adjust sensitivity if needed

        # > Convert to radians and apply sign for flexion
        rot_angle = np.clip(-(palm_rot) * scale_factor, -3.14159, 1.5708)
        flex_angle = np.clip(-(palm_flex) * scale_factor, -1.570796, 1.570796)

        # return {39: rot_angle, 40: flex_angle}
        return {39: rot_angle}
        # return {40: flex_angle}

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
        self._processFrame(frame)
        
        if not self.calibrated:
            return self._fallbackJointMapping()

        # > Compute joint angles
        palm_angles = self._computePalmJointAngles(alpha=0.3)
        # finger_angles = self._finger_to_joint_angles()

        # > Combine all joints
        joint_angles = {}
        joint_angles.update(palm_angles)
        # joint_angles.update(finger_angles)
        
        return joint_angles

    # * Fallback joint mapping before calibration.
    def _fallbackJointMapping(self):
        joints = {}
        eulers = self._quatsToEulers()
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

    # --------------------------------------------------------
    # Savitzky-Golay specific tuning functions (additive)
    # --------------------------------------------------------
    def tune_savgol_raw(self, filename):
        """
        Interactive Savitzky-Golay tuner for raw palm sensor data (accelerometer, gyroscope, magnetometer).
        Loads recorded data via self._readPalmMotionData(filename) and presents sliders to
        choose window length and polynomial order per sensor. Saves chosen parameters to
        self.raw_savgol_params = {'acc': (win, poly), 'gyro': (...), 'mag': (...)} and sets
        self.rawSmoothingMethod = 'savgol'.
        """
        samples, times, sample_rate, acc_data, gyro_data, mag_data = self._readPalmMotionData(filename)

        # basic validation
        n = len(times)
        if n < 5:
            print(f"Not enough samples ({n}) in {filename} for SavGol tuning")
            return

        # initial values
        init_win = min(11, n if n % 2 == 1 else n - 1)
        if init_win < 3:
            init_win = 3
        init_poly = min(3, init_win - 1)

        # create plots: 3x3 grid (sensor types x axes)
        fig, axes = plt.subplots(3, 3, figsize=(14, 10))
        sensor_data = [acc_data, gyro_data, mag_data]
        sensor_names = ['Accelerometer', 'Gyroscope', 'Magnetometer']
        axis_names = ['X', 'Y', 'Z']
        colors = ['red', 'green', 'blue']

        # initial smoothed outputs
        smoothed = []
        for s in sensor_data:
            s_s = np.zeros_like(s)
            for a in range(3):
                try:
                    s_s[:, a] = savgol_filter(s[:, a], init_win, init_poly)
                except Exception:
                    s_s[:, a] = s[:, a]
            smoothed.append(s_s)

        # plot raw + smoothed lines and keep references
        smooth_lines = []
        for col in range(3):
            for row in range(3):
                ax = axes[row, col]
                ax.plot(times, sensor_data[col][:, row], color=colors[row], linewidth=1, alpha=0.25)
                ln, = ax.plot(times, smoothed[col][:, row], color=colors[row], linewidth=2)
                ax.set_title(f"{sensor_names[col]} {axis_names[row]}")
                ax.grid(True, alpha=0.3)
                smooth_lines.append(ln)

        plt.tight_layout()
        plt.subplots_adjust(bottom=0.28)

        # Sliders: window length and poly order per sensor
        ax_win_acc = plt.axes([0.08, 0.18, 0.28, 0.03])
        ax_poly_acc = plt.axes([0.08, 0.13, 0.28, 0.03])
        ax_win_gyro = plt.axes([0.36, 0.18, 0.28, 0.03])
        ax_poly_gyro = plt.axes([0.36, 0.13, 0.28, 0.03])
        ax_win_mag = plt.axes([0.64, 0.18, 0.28, 0.03])
        ax_poly_mag = plt.axes([0.64, 0.13, 0.28, 0.03])

        win_acc_slider = Slider(ax_win_acc, 'Acc Window', 3, max(3, n if n % 2 == 1 else n-1), valinit=init_win, valstep=2)
        poly_acc_slider = Slider(ax_poly_acc, 'Acc Poly', 0, max(1, init_poly), valinit=init_poly, valstep=1)
        win_gyro_slider = Slider(ax_win_gyro, 'Gyro Window', 3, max(3, n if n % 2 == 1 else n-1), valinit=init_win, valstep=2)
        poly_gyro_slider = Slider(ax_poly_gyro, 'Gyro Poly', 0, max(1, init_poly), valinit=init_poly, valstep=1)
        win_mag_slider = Slider(ax_win_mag, 'Mag Window', 3, max(3, n if n % 2 == 1 else n-1), valinit=init_win, valstep=2)
        poly_mag_slider = Slider(ax_poly_mag, 'Mag Poly', 0, max(1, init_poly), valinit=init_poly, valstep=1)

        # Apply button
        ax_apply = plt.axes([0.82, 0.04, 0.14, 0.05])
        apply_btn = Button(ax_apply, 'Apply SavGol')

        def update_plots(val):
            # read sliders
            w_acc = int(win_acc_slider.val)
            p_acc = int(poly_acc_slider.val)
            w_gyro = int(win_gyro_slider.val)
            p_gyro = int(poly_gyro_slider.val)
            w_mag = int(win_mag_slider.val)
            p_mag = int(poly_mag_slider.val)

            # enforce odd window lengths
            if w_acc % 2 == 0:
                w_acc += 1
            if w_gyro % 2 == 0:
                w_gyro += 1
            if w_mag % 2 == 0:
                w_mag += 1

            param_list = [ (w_acc, p_acc), (w_gyro, p_gyro), (w_mag, p_mag) ]

            # apply and update lines
            idx = 0
            for col in range(3):
                w, p = param_list[col]
                for axis in range(3):
                    try:
                        y = savgol_filter(sensor_data[col][:, axis], w, p)
                    except Exception:
                        y = sensor_data[col][:, axis]
                    smooth_lines[idx].set_ydata(y)
                    idx += 1

            fig.canvas.draw_idle()

        def apply_settings(event):
            # Save chosen parameters to instance variables
            self.raw_savgol_params = {
                'acc': (int(win_acc_slider.val) | 1, int(poly_acc_slider.val)),
                'gyro': (int(win_gyro_slider.val) | 1, int(poly_gyro_slider.val)),
                'mag': (int(win_mag_slider.val) | 1, int(poly_mag_slider.val))
            }
            self.rawSmoothingMethod = 'savgol'
            print("Applied SavGol raw params:", self.raw_savgol_params)
            # provide visual feedback
            ax_apply.set_facecolor('lightgreen')
            fig.canvas.draw()

        # wire up
        win_acc_slider.on_changed(update_plots)
        poly_acc_slider.on_changed(update_plots)
        win_gyro_slider.on_changed(update_plots)
        poly_gyro_slider.on_changed(update_plots)
        win_mag_slider.on_changed(update_plots)
        poly_mag_slider.on_changed(update_plots)
        apply_btn.on_clicked(apply_settings)

        fig.suptitle('Savitzky-Golay Tuning - Raw Palm Sensors', fontsize=14)
        plt.show()

    def tune_savgol_euler(self, csv_filename):
        """
        Interactive Savitzky-Golay tuner for Euler angles derived from recorded quaternion data.
        Loads recorded motion data, processes it to quaternions (using existing processing path),
        converts to Euler angles, presents sliders to choose window length and poly order and
        saves chosen parameters to self.euler_savgol_params = {'window':w, 'poly':p}.
        """
        # Use existing pipeline to generate quaternions from the CSV samples
        samples, times, sample_rate, palm_accels, palm_gyros, palm_mags = self._readPalmMotionData(csv_filename)

        # Ensure calibration exists before processing
        try:
            self._calibrateFromCSV(r"H:\Y4 S2\Skripsie\SkripsieCode\Python Files\RoboticHand\palm_calibration.csv")
        except Exception:
            pass

        # Process samples through existing pipeline to populate self.betaTestQuaternions
        self._reset_filters()
        self.betaTestQuaternions = []
        self._processSamples(samples, times)
        quats = np.array(self.betaTestQuaternions)
        if quats.size == 0:
            print("No quaternions were produced from samples; aborting Euler SavGol tuning.")
            return

        # Convert to Euler angles (YZX as elsewhere)
        rotations = R.from_quat(quats)
        eulers = rotations.as_euler('YZX', degrees=True)  # columns: yaw, pitch, roll

        n = len(times)
        if n < 5:
            print(f"Not enough samples ({n}) for SavGol tuning on Euler data")
            return

        init_win = min(11, n if n % 2 == 1 else n - 1)
        init_poly = min(3, init_win - 1)

        fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
        labels = ['Yaw', 'Pitch', 'Roll']
        colors = ['r', 'g', 'b']

        smooth_lines = []
        for i in range(3):
            ax[i].plot(times, eulers[:, i], color=colors[i], alpha=0.25)
            ln, = ax[i].plot(times, savgol_filter(eulers[:, i], init_win, init_poly), color=colors[i], linewidth=2)
            ax[i].set_ylabel(labels[i])
            ax[i].grid(True, alpha=0.3)
            smooth_lines.append(ln)

        plt.tight_layout()
        plt.subplots_adjust(bottom=0.25)

        ax_win = plt.axes([0.12, 0.12, 0.5, 0.03])
        ax_poly = plt.axes([0.12, 0.06, 0.5, 0.03])
        win_slider = Slider(ax_win, 'Window', 3, max(3, n if n % 2 == 1 else n-1), valinit=init_win, valstep=2)
        poly_slider = Slider(ax_poly, 'Poly', 0, max(1, init_poly), valinit=init_poly, valstep=1)

        ax_apply = plt.axes([0.66, 0.06, 0.2, 0.06])
        apply_btn = Button(ax_apply, 'Apply SavGol Euler')

        def update(val):
            w = int(win_slider.val)
            p = int(poly_slider.val)
            if w % 2 == 0:
                w += 1
            for i in range(3):
                try:
                    y = savgol_filter(eulers[:, i], w, p)
                except Exception:
                    y = eulers[:, i]
                smooth_lines[i].set_ydata(y)
            fig.canvas.draw_idle()

        def apply_euler(event):
            w = int(win_slider.val) | 1
            p = int(poly_slider.val)
            self.euler_savgol_params = {'window': w, 'poly': p}
            print("Applied Euler SavGol params:", self.euler_savgol_params)
            ax_apply.set_facecolor('lightgreen')
            fig.canvas.draw()

        win_slider.on_changed(update)
        poly_slider.on_changed(update)
        apply_btn.on_clicked(apply_euler)

        fig.suptitle('Savitzky-Golay Tuning - Euler Angles', fontsize=14)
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
        self.betaTestQuaternions = []

        # Reset quaternion continuity tracking for both world and calibrated frames
        self._prev_palm_quat = None
        self._prev_calib_quat = None

    # * Dynamically update sample rate for Madgwick filters.
    def update_sample_rate(self, new_rate):
        """Update the sample rate for all Madgwick filters."""
        self.sample_rate = new_rate
        
        # > Update palm sample rate
        self.madgwickPalm.frequency = new_rate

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
    
    def plotCalibrationData(self, csv_filename=None):
        """
        Plot comprehensive calibration data visualization.
        
        Args:
            csv_filename (str, optional): Path to CSV file containing calibration data.
                                        If None, uses current class data.
                                        
        The function creates an 8-panel visualization showing:
        1. 3D world frame orientations
        2. 3D calibrated frame orientations  
        3. Euler angles comparison
        4. World frame quaternion components
        5. Calibrated frame quaternion components
        6. Angular differences polar plot
        7. Quaternion magnitude validation
        8. Summary statistics
        
        If csv_filename is provided, loads data from that file.
        Otherwise, requires the hand to be calibrated and uses current data.
        
        Automatically saves calibration data to 'quat_plot.csv' during calibration.
        """
        import numpy as np
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d import Axes3D
        from scipy.spatial.transform import Rotation as R
        import matplotlib.patches as patches

        # Determine data source
        if csv_filename is not None:
            # Load data from CSV file
            try:
                world_quats, cal_quats, angles = self._loadCalibrationDataFromCSV(csv_filename)
                if self.debug:
                    print(f"Loaded calibration data from: {csv_filename}")
            except Exception as e:
                print(f"Error loading calibration data from CSV: {e}")
                return
        else:
            # Use current class data
            # Check if calibration was completed
            if not self.calibrated:
                print("Error: Hand not calibrated. Cannot plot calibration data.")
                return
                
            # Check if required calibration quaternions exist
            required_vars = ['palmQuatFlat_WorldFrame', 'palmQuatRight_WorldFrame', 
                            'palmQuatLeft_WorldFrame', 'palmQuatUpsideDown_WorldFrame']
            missing_vars = [var for var in required_vars if not hasattr(self, var)]
            
            if missing_vars:
                print(f"Error: Missing calibration data: {missing_vars}")
                return

            # Collect world frame quaternions
            world_quats = {
                'Flat Palm': self.palmQuatFlat_WorldFrame,
                'Right Tilt': self.palmQuatRight_WorldFrame,
                'Left Tilt': self.palmQuatLeft_WorldFrame,
                'Upside Down': self.palmQuatUpsideDown_WorldFrame
            }
            
            # Collect calibrated frame quaternions
            # In calibrated frame, flat palm should be identity quaternion [0,0,0,1]
            # Other positions should show their relative rotation from flat palm
            cal_quats = {
                'Flat Palm': np.array([0, 0, 0, 1]),  # Identity quaternion in calibrated frame
                'Right Tilt': self.palmQuatRight_CalibratedFrame,
                'Left Tilt': self.palmQuatLeft_CalibratedFrame,
                'Upside Down': self.palmQuatUpsideDown_CalibratedFrame
            }
            
            # Debug output to show the difference
            if self.debug:
                print("\n=== QUATERNION COMPARISON FOR VISUALIZATION ===")
                print("World Frame Quaternions:")
                for name, quat in world_quats.items():
                    print(f"  {name}: {quat}")
                print("\nCalibrated Frame Quaternions:")
                for name, quat in cal_quats.items():
                    print(f"  {name}: {quat}")
                print("=========================================\n")
            
            # Compute calibration angles (compute them here instead of using missing instance variables)
            try:
                angles_right, angles_left, angles_upside_down = self._computeAngles()
                angles = {
                    'Right Tilt': angles_right,
                    'Left Tilt': angles_left,
                    'Upside Down': angles_upside_down
                }
            except Exception as e:
                print(f"Error computing angles: {e}")
                # Fallback: compute manually
                R_flat = R.from_quat(self.palmQuatFlat_WorldFrame)
                R_right = R.from_quat(self.palmQuatRight_WorldFrame)
                R_left = R.from_quat(self.palmQuatLeft_WorldFrame) 
                R_upside_down = R.from_quat(self.palmQuatUpsideDown_WorldFrame)
                
                R_rel_right = R_flat.inv() * R_right
                R_rel_left = R_flat.inv() * R_left
                R_rel_upside_down = R_flat.inv() * R_upside_down
                
                angles = {
                    'Right Tilt': R_rel_right.as_euler('yzx', degrees=True),
                    'Left Tilt': R_rel_left.as_euler('yzx', degrees=True), 
                    'Upside Down': R_rel_upside_down.as_euler('yzx', degrees=True)
                }

        def quaternion_to_rotation_matrix(q):
            """Convert quaternion [x, y, z, w] to rotation matrix"""
            return R.from_quat(q).as_matrix()

        def plot_frame(ax, rotation_matrix, origin=[0, 0, 0], scale=1.0, label="", alpha=0.8):
            """Plot a coordinate frame as a solid colored cube"""
            from mpl_toolkits.mplot3d.art3d import Poly3DCollection
            origin = np.array(origin)
            
            # Define cube vertices in local coordinate system (unit cube)
            cube_size = scale * 0.5  # Half-size for centered cube
            local_vertices = np.array([
                [-cube_size, -cube_size, -cube_size],  # 0: bottom-left-back
                [cube_size, -cube_size, -cube_size],   # 1: bottom-right-back
                [cube_size, cube_size, -cube_size],    # 2: bottom-right-front
                [-cube_size, cube_size, -cube_size],   # 3: bottom-left-front
                [-cube_size, -cube_size, cube_size],   # 4: top-left-back
                [cube_size, -cube_size, cube_size],    # 5: top-right-back
                [cube_size, cube_size, cube_size],     # 6: top-right-front
                [-cube_size, cube_size, cube_size]     # 7: top-left-front
            ])
            
            # Transform vertices by rotation matrix and translate to origin
            world_vertices = np.array([origin + rotation_matrix @ vertex for vertex in local_vertices])
            
            # Define faces as lists of vertex indices (counter-clockwise when viewed from outside)
            faces = [
                [world_vertices[4], world_vertices[5], world_vertices[6], world_vertices[7]],  # Top face (red)
                [world_vertices[0], world_vertices[3], world_vertices[2], world_vertices[1]],  # Bottom face (blue)
                [world_vertices[1], world_vertices[2], world_vertices[6], world_vertices[5]],  # Right face (no color)
                [world_vertices[0], world_vertices[4], world_vertices[7], world_vertices[3]],  # Left face (no color)
                [world_vertices[2], world_vertices[3], world_vertices[7], world_vertices[6]],  # Front face (no color)
                [world_vertices[0], world_vertices[1], world_vertices[5], world_vertices[4]]   # Back face (no color)
            ]
            
            # Define colors for each face
            face_colors = ['red', 'blue', 'white', 'white', 'white', 'white']
            
            # Create and add the solid faces
            for i, (face, color) in enumerate(zip(faces, face_colors)):
                poly3d = [[face[j] for j in range(len(face))]]
                ax.add_collection3d(Poly3DCollection(poly3d, facecolors=color, alpha=alpha, edgecolors='black', linewidths=0.5))
            
            # Add position label above the cube
            if label:
                top_center = origin + rotation_matrix @ np.array([0, 0, cube_size * 1.5])
                ax.text(top_center[0], top_center[1], top_center[2], label, 
                    fontsize=10, ha='center', weight='bold',
                    bbox=dict(boxstyle='round,pad=0.3', facecolor='white', alpha=0.8))

        # Create figure with subplots
        fig = plt.figure(figsize=(20, 12))
        
        # TOP ROW
        # 1. World Frame Orientations (3D) - Top left
        ax1 = fig.add_subplot(2, 4, 1, projection='3d')
        ax1.set_title('World Frame Orientations', fontsize=14, weight='bold')
        
        positions = [[0, 0, 0], [3, 0, 0], [0, 3, 0], [3, 3, 0]]
        
        for i, (name, quat) in enumerate(world_quats.items()):
            rot_mat = quaternion_to_rotation_matrix(quat)
            plot_frame(ax1, rot_mat, positions[i], scale=1.2, label=name, alpha=0.8)
        
        ax1.set_xlim([-2, 5])
        ax1.set_ylim([-2, 5])
        ax1.set_zlim([-2, 3])
        ax1.set_xlabel('X')
        ax1.set_ylabel('Y')
        ax1.set_zlabel('Z')
        
        # 2. Calibrated Frame Orientations (3D) - Top center
        ax2 = fig.add_subplot(2, 4, 2, projection='3d')
        ax2.set_title('Calibrated Frame Orientations', fontsize=14, weight='bold')
        
        for i, (name, quat) in enumerate(cal_quats.items()):
            rot_mat = quaternion_to_rotation_matrix(quat)
            plot_frame(ax2, rot_mat, positions[i], scale=1.2, label=name, alpha=0.8)
        
        ax2.set_xlim([-2, 5])
        ax2.set_ylim([-2, 5])
        ax2.set_zlim([-2, 3])
        ax2.set_xlabel('X')
        ax2.set_ylabel('Y')
        ax2.set_zlabel('Z')
        
        # 3. Calibrated Euler Angles (Bar Chart) - Top left of center
        ax3 = fig.add_subplot(2, 4, 3)
        ax3.set_title('Calibrated Euler Angles', fontsize=14, weight='bold')
        
        positions_bar = np.arange(len(angles))
        width = 0.25
        
        roll_vals = [angles[name][0] for name in angles.keys()]
        pitch_vals = [angles[name][1] for name in angles.keys()]
        yaw_vals = [angles[name][2] for name in angles.keys()]
        
        ax3.bar(positions_bar - width, roll_vals, width, label='Roll', alpha=0.8, color='red')
        ax3.bar(positions_bar, pitch_vals, width, label='Pitch', alpha=0.8, color='green')
        ax3.bar(positions_bar + width, yaw_vals, width, label='Yaw', alpha=0.8, color='blue')
        
        ax3.set_xlabel('Calibration Position')
        ax3.set_ylabel('Angle (degrees)')
        ax3.set_xticks(positions_bar)
        ax3.set_xticklabels(['Right Tilt', 'Left Tilt', 'Upside Down'], rotation=0)
        ax3.legend()
        ax3.grid(True, alpha=0.3)
        
        # BOTTOM ROW
        # 4. World Frame Quaternion Components - Bottom left
        ax4 = fig.add_subplot(2, 4, 5)
        ax4.set_title('World Frame Quaternion Components', fontsize=14, weight='bold')
        
        names = list(world_quats.keys())
        x_pos = np.arange(len(names))
        
        # Quaternions are in [x,y,z,w] format (SciPy format)
        x_vals = [world_quats[name][0] for name in names]
        y_vals = [world_quats[name][1] for name in names]
        z_vals = [world_quats[name][2] for name in names]
        w_vals = [world_quats[name][3] for name in names]
        
        width_quat = 0.2
        ax4.bar(x_pos - 1.5*width_quat, x_vals, width_quat, label='x', alpha=0.8, color='red')
        ax4.bar(x_pos - 0.5*width_quat, y_vals, width_quat, label='y', alpha=0.8, color='green')
        ax4.bar(x_pos + 0.5*width_quat, z_vals, width_quat, label='z', alpha=0.8, color='blue')
        ax4.bar(x_pos + 1.5*width_quat, w_vals, width_quat, label='w', alpha=0.8, color='purple')
        
        ax4.set_xlabel('Calibration Position')
        ax4.set_ylabel('Quaternion Component Value')
        ax4.set_xticks(x_pos)
        ax4.set_xticklabels(names, rotation=45)
        ax4.legend()
        ax4.grid(True, alpha=0.3)
        
        # 5. Calibrated Frame Quaternion Components - Bottom center
        ax5 = fig.add_subplot(2, 4, 6)
        ax5.set_title('Calibrated Frame Quaternion Components', fontsize=14, weight='bold')
        
        # Quaternions are in [x,y,z,w] format (SciPy format)
        x_vals_cal = [cal_quats[name][0] for name in names]
        y_vals_cal = [cal_quats[name][1] for name in names]
        z_vals_cal = [cal_quats[name][2] for name in names]
        w_vals_cal = [cal_quats[name][3] for name in names]
        
        ax5.bar(x_pos - 1.5*width_quat, x_vals_cal, width_quat, label='x', alpha=0.8, color='red')
        ax5.bar(x_pos - 0.5*width_quat, y_vals_cal, width_quat, label='y', alpha=0.8, color='green')
        ax5.bar(x_pos + 0.5*width_quat, z_vals_cal, width_quat, label='z', alpha=0.8, color='blue')
        ax5.bar(x_pos + 1.5*width_quat, w_vals_cal, width_quat, label='w', alpha=0.8, color='purple')
        
        ax5.set_xlabel('Calibration Position')
        ax5.set_ylabel('Quaternion Component Value')
        ax5.set_xticks(x_pos)
        ax5.set_xticklabels(names, rotation=45)
        ax5.legend()
        ax5.grid(True, alpha=0.3)
        
        # 6. Angular Differences - Bottom right of center
        ax6 = fig.add_subplot(2, 4, 7, projection='polar')
        ax6.set_title('Angular Differences from Flat Palm\n(Degrees)', fontsize=14, weight='bold', pad=20)
        
        # Calculate angular differences from flat palm (quaternion already in [x,y,z,w] format)
        flat_rot = R.from_quat(cal_quats['Flat Palm'])
        
        theta = np.linspace(0, 2*np.pi, len(angles), endpoint=False)
        
        for i, (name, angle_set) in enumerate(angles.items()):
            # Use the magnitude of the angle vector as radius
            magnitude = np.linalg.norm(angle_set)
            ax6.plot(theta[i], magnitude, 'o', markersize=10, label=name)
            ax6.text(theta[i], magnitude + 10, name, ha='center', va='center')
        
        ax6.set_ylim(0, 200)
        ax6.grid(True)
        
        # RIGHT SIDE - Summary spanning both rows
        ax_summary = plt.subplot2grid((2, 4), (0, 3), rowspan=2)
        ax_summary.axis('off')
        ax_summary.set_title('Calibration Summary', fontsize=14, weight='bold')
        
        # Calculate quaternion magnitudes for summary
        world_mags = [np.linalg.norm(quat) for quat in world_quats.values()]
        cal_mags = [np.linalg.norm(quat) for quat in cal_quats.values()]
        
        # Create summary text
        summary_text = """
CALIBRATION ANALYSIS:

Quaternion Magnitudes:
• World Frame: {:.3f} - {:.3f}
• Calibrated Frame: {:.3f} - {:.3f}

Max Angular Differences:
• Right Tilt: {:.1f}°
• Left Tilt: {:.1f}°  
• Upside Down: {:.1f}°

Calibration Quality:
• All quaternions normalized: {}
• Max deviation from unit: {:.4f}

Position Summary:
• Flat Palm: Reference (0°)
• Right Tilt: {:.1f}° rotation
• Left Tilt: {:.1f}° rotation  
• Upside Down: {:.1f}° rotation
        """.format(
            min(world_mags), max(world_mags),
            min(cal_mags), max(cal_mags),
            np.linalg.norm(angles['Right Tilt']),
            np.linalg.norm(angles['Left Tilt']),
            np.linalg.norm(angles['Upside Down']),
            "✓" if all(abs(m - 1.0) < 0.01 for m in world_mags + cal_mags) else "✗",
            max([abs(m - 1.0) for m in world_mags + cal_mags]),
            np.linalg.norm(angles['Right Tilt']),
            np.linalg.norm(angles['Left Tilt']),
            np.linalg.norm(angles['Upside Down'])
        )
        
        ax_summary.text(0.05, 0.95, summary_text, transform=ax_summary.transAxes, fontsize=11,
                       verticalalignment='top', fontfamily='monospace',
                       bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8))
        
        plt.tight_layout()
        
        # Save plot with timestamp
        timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f'calibration_visualization_{timestamp}.png'
        plt.savefig(filename, dpi=300, bbox_inches='tight')
        
        if self.debug:
            print(f"Calibration visualization saved as: {filename}")
        
        plt.show()

    def _saveCalibrationDataToCSV(self, filename="quat_plot.csv"):
        """
        Save calibration data to CSV file for later plotting.
        
        Args:
            filename: Name of the CSV file to save
        """
        try:
            timestamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            
            with open(filename, 'w', newline='') as csvfile:
                writer = csv.writer(csvfile)
                
                # Write metadata header
                writer.writerow(['# Calibration Data Export'])
                writer.writerow(['# Timestamp:', timestamp])
                writer.writerow(['# Sample Rate:', self.sample_rate])
                writer.writerow(['# Madgwick Beta:', self.madgBeta])
                writer.writerow(['# Quaternion Format: [x,y,z,w] (SciPy)'])
                writer.writerow([])  # Empty row
                
                # Write column headers
                headers = [
                    'Position', 
                    'World_Quat_X', 'World_Quat_Y', 'World_Quat_Z', 'World_Quat_W',
                    'Calib_Quat_X', 'Calib_Quat_Y', 'Calib_Quat_Z', 'Calib_Quat_W',
                    'Angle_Roll_Deg', 'Angle_Pitch_Deg', 'Angle_Yaw_Deg'
                ]
                writer.writerow(headers)
                
                # Write data rows
                positions = ['Flat Palm', 'Right Tilt', 'Left Tilt', 'Upside Down']
                world_quats = [
                    self.palmQuatFlat_WorldFrame,
                    self.palmQuatRight_WorldFrame, 
                    self.palmQuatLeft_WorldFrame,
                    self.palmQuatUpsideDown_WorldFrame
                ]
                calib_quats = [
                    self.palmQuat_Calibrated,
                    self.palmQuatRight_CalibratedFrame,
                    self.palmQuatLeft_CalibratedFrame, 
                    self.palmQuatUpsideDown_CalibratedFrame
                ]
                
                # Compute angles
                try:
                    angles_right, angles_left, angles_upside_down = self._computeAngles()
                    all_angles = [np.zeros(3), angles_right, angles_left, angles_upside_down]
                except:
                    all_angles = [np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)]
                
                for i, position in enumerate(positions):
                    row = [position]
                    # World quaternion [x,y,z,w]
                    row.extend(world_quats[i])
                    # Calibrated quaternion [x,y,z,w]  
                    row.extend(calib_quats[i])
                    # Angles [roll, pitch, yaw] in degrees
                    row.extend(all_angles[i])
                    writer.writerow(row)
                    
            if self.debug:
                print(f"Calibration data saved to: {filename}")
                
        except Exception as e:
            if self.debug:
                print(f"Error saving calibration data: {e}")
    
    def _loadCalibrationDataFromCSV(self, filename):
        """
        Load calibration data from CSV file.
        
        Args:
            filename: Path to the CSV file to load
            
        Returns:
            tuple: (world_quats, calib_quats, angles) dictionaries
        """
        world_quats = {}
        calib_quats = {}
        angles = {}
        
        with open(filename, 'r') as csvfile:
            reader = csv.reader(csvfile)
            
            # Skip metadata lines (lines starting with #)
            for row in reader:
                if len(row) == 0 or (len(row) > 0 and row[0].startswith('#')):
                    continue
                    
                # Check if this is the header row
                if row[0] == 'Position':
                    continue
                    
                # Parse data row
                position = row[0]
                world_quat = [float(row[1]), float(row[2]), float(row[3]), float(row[4])]
                calib_quat = [float(row[5]), float(row[6]), float(row[7]), float(row[8])]
                angle_data = [float(row[9]), float(row[10]), float(row[11])]
                
                world_quats[position] = np.array(world_quat)
                calib_quats[position] = np.array(calib_quat)
                
                # Only store angles for non-flat positions
                if position != 'Flat Palm':
                    angles[position] = np.array(angle_data)
                    
        return world_quats, calib_quats, angles

    def plot_recorded_quaternion_euler_angles(self, csv_filename):
        """
        Read recorded quaternion CSV file and plot Euler angles over time.
        
        Args:
            csv_filename: Path to the CSV file created by the record mode
        """
        import csv
        import matplotlib.pyplot as plt
        from scipy.spatial.transform import Rotation as R
        
        # Read CSV data
        times = []
        world_quats = []
        calib_quats = []
        palm_accels = []
        palm_gyros = []
        
        try:
            with open(csv_filename, 'r') as csvfile:
                reader = csv.DictReader(csvfile)
                
                for row in reader:
                    times.append(float(row['Time']))
                    
                    # Read world quaternions [x,y,z,w]
                    world_quat = [
                        float(row['World_Quat_X']),
                        float(row['World_Quat_Y']),
                        float(row['World_Quat_Z']),
                        float(row['World_Quat_W'])
                    ]
                    world_quats.append(world_quat)
                    
                    # Read calibrated quaternions [x,y,z,w]
                    calib_quat = [
                        float(row['Calib_Quat_X']),
                        float(row['Calib_Quat_Y']),
                        float(row['Calib_Quat_Z']),
                        float(row['Calib_Quat_W'])
                    ]
                    calib_quats.append(calib_quat)
                    
                    # Read palm accelerometer data [x,y,z]
                    palm_accel = [
                        float(row['Palm_Acc_X']),
                        float(row['Palm_Acc_Y']),
                        float(row['Palm_Acc_Z'])
                    ]
                    palm_accels.append(palm_accel)
                    
                    # Read palm gyroscope data [x,y,z]
                    palm_gyro = [
                        float(row['Palm_Gyr_X']),
                        float(row['Palm_Gyr_Y']),
                        float(row['Palm_Gyr_Z'])
                    ]
                    palm_gyros.append(palm_gyro)
                    
        except FileNotFoundError:
            print(f"Error: Could not find file '{csv_filename}'")
            return
        except Exception as e:
            print(f"Error reading CSV file: {e}")
            return
        
        if len(times) == 0:
            print("No data found in CSV file")
            return
            
        # Convert to numpy arrays
        times = np.array(times)
        world_quats = np.array(world_quats)
        calib_quats = np.array(calib_quats)
        palm_accels = np.array(palm_accels)
        palm_gyros = np.array(palm_gyros)
        
        # Convert quaternions to Euler angles
        world_eulers = []
        calib_eulers = []
        
        for quat in world_quats:
            try:
                rot = R.from_quat(quat)
                euler = rot.as_euler('YZX', degrees=True)  # Same order as your Hand class
                world_eulers.append(euler)
            except:
                world_eulers.append([0, 0, 0])  # Default if quaternion is invalid
        
        for quat in calib_quats:
            try:
                rot = R.from_quat(quat)
                euler = rot.as_euler('YZX', degrees=True)  # Same order as your Hand class
                calib_eulers.append(euler)
            except:
                calib_eulers.append([0, 0, 0])  # Default if quaternion is invalid
        
        world_eulers = np.array(world_eulers)
        calib_eulers = np.array(calib_eulers)
        
        # Calculate accelerometer-based orientation angles
        # Normalize accelerometer vectors
        accel_norms = np.linalg.norm(palm_accels, axis=1)
        accel_normalized = palm_accels / accel_norms[:, np.newaxis]
        
        # Calculate tilt angles from accelerometer
        # Roll: rotation about X-axis (tilt left/right)
        accel_roll = np.degrees(np.arctan2(accel_normalized[:, 1], accel_normalized[:, 2]))
        
        # Pitch: rotation about Y-axis (tilt forward/back)  
        accel_pitch = np.degrees(np.arctan2(-accel_normalized[:, 0], 
                                           np.sqrt(accel_normalized[:, 1]**2 + accel_normalized[:, 2]**2)))
        
        # For yaw, we can't determine it from accelerometer alone, so we'll use gyroscope integration
        # Simple integration of gyroscope Z-axis for yaw estimate
        dt_values = np.diff(times)
        dt_values = np.append(dt_values, dt_values[-1])  # Repeat last dt for same length
        accel_yaw = np.cumsum(palm_gyros[:, 2] * dt_values)  # Integrate gyro Z for yaw estimate
        accel_yaw = np.degrees(accel_yaw)
        
        accel_eulers = np.column_stack([accel_roll, accel_pitch, accel_yaw])
        
        # Create plots with 3 rows for quaternion world, quaternion calibrated, and accelerometer comparison
        fig, axes = plt.subplots(3, 3, figsize=(15, 15))
        fig.suptitle(f'Orientation Analysis: Quaternion vs Accelerometer\nFile: {csv_filename}', fontsize=16, fontweight='bold')
        
        euler_labels = ['Roll (Y)', 'Pitch (Z)', 'Yaw (X)']
        colors = ['red', 'green', 'blue']
        
        # Plot World Frame Euler angles
        for i in range(3):
            axes[0, i].plot(times, world_eulers[:, i], color=colors[i], linewidth=2, label=f'World {euler_labels[i]}')
            axes[0, i].set_title(f'World Frame - {euler_labels[i]}')
            axes[0, i].set_xlabel('Time (s)')
            axes[0, i].set_ylabel('Angle (degrees)')
            axes[0, i].grid(True, alpha=0.3)
            axes[0, i].legend()
            
            # Add statistics
            mean_angle = np.mean(world_eulers[:, i])
            std_angle = np.std(world_eulers[:, i])
            min_angle = np.min(world_eulers[:, i])
            max_angle = np.max(world_eulers[:, i])
            range_angle = max_angle - min_angle
            
            stats_text = f'Mean: {mean_angle:.1f}°\nStd: {std_angle:.1f}°\nRange: {range_angle:.1f}°'
            axes[0, i].text(0.02, 0.98, stats_text, transform=axes[0, i].transAxes, 
                           verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8),
                           fontsize=8)
        
        # Plot Calibrated Frame Euler angles  
        for i in range(3):
            axes[1, i].plot(times, calib_eulers[:, i], color=colors[i], linewidth=2, label=f'Calibrated {euler_labels[i]}')
            axes[1, i].set_title(f'Calibrated Frame - {euler_labels[i]}')
            axes[1, i].set_xlabel('Time (s)')
            axes[1, i].set_ylabel('Angle (degrees)')
            axes[1, i].grid(True, alpha=0.3)
            axes[1, i].legend()
            
            # Add statistics
            mean_angle = np.mean(calib_eulers[:, i])
            std_angle = np.std(calib_eulers[:, i])
            min_angle = np.min(calib_eulers[:, i])
            max_angle = np.max(calib_eulers[:, i])
            range_angle = max_angle - min_angle
            
            stats_text = f'Mean: {mean_angle:.1f}°\nStd: {std_angle:.1f}°\nRange: {range_angle:.1f}°'
            axes[1, i].text(0.02, 0.98, stats_text, transform=axes[1, i].transAxes, 
                           verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8),
                           fontsize=8)
        
        # Plot Accelerometer-based orientation angles with quaternion comparison
        accel_labels = ['Roll (Accel)', 'Pitch (Accel)', 'Yaw (Gyro Int)']
        for i in range(3):
            # Plot accelerometer-based angles
            axes[2, i].plot(times, accel_eulers[:, i], color=colors[i], linewidth=2, alpha=0.8, label=accel_labels[i])
            # Overlay calibrated quaternion angles for comparison
            axes[2, i].plot(times, calib_eulers[:, i], color=colors[i], linewidth=1, linestyle='--', alpha=0.6, label=f'Quat {euler_labels[i]}')
            
            axes[2, i].set_title(f'Accelerometer vs Quaternion - {euler_labels[i]}')
            axes[2, i].set_xlabel('Time (s)')
            axes[2, i].set_ylabel('Angle (degrees)')
            axes[2, i].grid(True, alpha=0.3)
            axes[2, i].legend()
            
            # Add statistics for accelerometer data
            mean_accel = np.mean(accel_eulers[:, i])
            std_accel = np.std(accel_eulers[:, i])
            range_accel = np.max(accel_eulers[:, i]) - np.min(accel_eulers[:, i])
            
            # Calculate difference between methods
            diff = accel_eulers[:, i] - calib_eulers[:, i]
            mean_diff = np.mean(diff)
            std_diff = np.std(diff)
            
            stats_text = f'Accel: Mean={mean_accel:.1f}°, Std={std_accel:.1f}°\nDiff: Mean={mean_diff:.1f}°, Std={std_diff:.1f}°'
            axes[2, i].text(0.02, 0.98, stats_text, transform=axes[2, i].transAxes, 
                           verticalalignment='top', bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8),
                           fontsize=8)
        
        plt.tight_layout()
        plt.suptitle(f'Quaternion vs Accelerometer Orientation Analysis - {os.path.basename(csv_filename)}', 
                     fontsize=16, y=0.1)
        plt.subplots_adjust(top=0.95, hspace=0.3, wspace=0.3)
        
        # Save plot
        plot_filename = csv_filename.replace('.csv', '_euler_plot.png')
        plt.savefig(plot_filename, dpi=300, bbox_inches='tight')
        print(f"Euler angle plot saved as: {plot_filename}")
        
        plt.show()
        
        # Print summary statistics
        print(f"\n=== RECORDING SUMMARY ===")
        print(f"Duration: {times[-1]:.2f} seconds")
        print(f"Samples: {len(times)}")
        print(f"Average sample rate: {len(times)/times[-1]:.1f} Hz")
        
        print(f"\n=== WORLD FRAME EULER ANGLES ===")
        for i, label in enumerate(euler_labels):
            print(f"{label}: Mean={np.mean(world_eulers[:, i]):.1f}°, Std={np.std(world_eulers[:, i]):.1f}°, Range={np.max(world_eulers[:, i])-np.min(world_eulers[:, i]):.1f}°")
        
        print(f"\n=== CALIBRATED FRAME EULER ANGLES ===")
        for i, label in enumerate(euler_labels):
            print(f"{label}: Mean={np.mean(calib_eulers[:, i]):.1f}°, Std={np.std(calib_eulers[:, i]):.1f}°, Range={np.max(calib_eulers[:, i])-np.min(calib_eulers[:, i]):.1f}°")

    def _smoothEulerAngles(self, euler_angles, alpha=0.1):
        """
        Smooth Euler angles using exponential moving average (EMA).
        
        Parameters:
            euler_angles: np.array of shape (N, 3) where N = number of samples
            alpha: smoothing factor, 0 < alpha <= 1
                smaller alpha = more smoothing, larger alpha = more responsive
        """
        if len(euler_angles) == 0:
            return
            
        smoothed_angles = np.zeros_like(euler_angles)
        smoothed_angles[0] = euler_angles[0]  # Initialize first value
        
        for t in range(1, len(euler_angles)):
            smoothed_angles[t] = alpha * euler_angles[t] + (1 - alpha) * smoothed_angles[t-1]
        
        # Update the input array in place
        euler_angles[:, :] = smoothed_angles

# region LIVE SMOOTHING FUNCTIONS
    # --------------------------------------------------------
    # --------------- LIVE SMOOTHING FUNCTIONS ---------------
    # --------------------------------------------------------
    
    # * Initialize live smoothing state variables
    def _initLiveSmoothing(self, data_type='default'):
        """
        Initialize live smoothing state variables for a specific data type
        
        Parameters:
            data_type: str, identifier for the data type ('raw_sensors', 'euler_angles', 'default')
        """
        if not hasattr(self, '_live_smoothing_states'):
            self._live_smoothing_states = {}
            
        if data_type not in self._live_smoothing_states:
            self._live_smoothing_states[data_type] = {
                # EMA state
                'ema_prev': None,
                
                # Kalman filter state  
                'kalman_state': None,
                'kalman_covariance': None,
                
                # Savitzky-Golay buffer
                'savgol_buffer': None,
                'savgol_buffer_size': 11,  # Default window size
                
                # Gaussian filter buffer
                'gaussian_buffer': None,
                'gaussian_buffer_size': 15,  # Default buffer size
                
                # Median filter buffer
                'median_buffer': None,
                'median_buffer_size': 7,  # Default window size
            }

    # * Reset live smoothing state variables
    def _resetLiveSmoothing(self, data_type=None):
        """
        Reset live smoothing state variables
        
        Parameters:
            data_type: str, specific data type to reset, or None to reset all
        """
        if not hasattr(self, '_live_smoothing_states'):
            return
            
        if data_type is None:
            # Reset all data types
            self._live_smoothing_states = {}
        else:
            # Reset specific data type
            if data_type in self._live_smoothing_states:
                del self._live_smoothing_states[data_type]
    
    def _resetRawSensorSmoothing(self):
        """Reset smoothing state for raw sensor data."""
        self._resetLiveSmoothing('raw_sensors')
        
    def _resetEulerAngleSmoothing(self):
        """Reset smoothing state for Euler angle data."""
        self._resetLiveSmoothing('euler_angles')
        
    def _resetAllSmoothing(self):
        """Reset all smoothing states."""
        self._resetLiveSmoothing(None)

    # * Convenience methods for different data types
    def smoothRawSensorData(self, raw_sensor_data, method=None, alpha=None):
        """
        Smooth incoming raw sensor data (accel, gyro, mag for palm + 5 fingers).
        
        Parameters:
            raw_sensor_data: np.array of shape (39,) - raw sensor values
            method: smoothing method or None for default
            alpha: smoothing parameter or None for default
            
        Returns:
            smoothed_data: np.array of shape (39,)
        """
        # Respect explicit method/alpha if provided, otherwise use raw defaults
        if method is None:
            method = self.rawSmoothingMethod
        # alpha may be None to allow the underlying method to choose defaults
        return self._applyLiveSmoothing(raw_sensor_data, method, alpha, 'raw_sensors')
    
    def smoothEulerAngles(self, euler_angles, method=None, alpha=None):
        """
        Smooth computed Euler angles (3 angles × 6 sensors).
        
        Parameters:
            euler_angles: np.array of shape (6, 3) or (3,) - Euler angles for palm + 5 fingers
            method: smoothing method or None for default
            alpha: smoothing parameter or None for default
            
        Returns:
            smoothed_data: np.array of same shape as input
        """
        return self._applyLiveSmoothing(euler_angles, method, alpha, 'euler_angles')
    
    def resetRawSensorSmoothing(self):
        """Reset smoothing state for raw sensor data."""
        self._resetLiveSmoothing('raw_sensors')
        
    def resetEulerAngleSmoothing(self):
        """Reset smoothing state for Euler angle data."""
        self._resetLiveSmoothing('euler_angles')
        
    def resetAllSmoothing(self):
        """Reset all smoothing states."""
        self._resetLiveSmoothing(None)

    # * Exponential Moving Average (EMA) smoothing applied to live incoming data
    def _smoothWithEMA(self, new_data, alpha=None, data_type='default'):
        """
        Apply EMA smoothing to live incoming data.
        
        Parameters:
            new_data: np.array of shape (n,) or (m, n) - new data point(s)
            alpha: smoothing factor, uses self.quatAlpha if None
            data_type: str, identifier for data type ('raw_sensors', 'euler_angles', 'default')
            
        Returns:
            smoothed_data: np.array of same shape as new_data
        """
        self._initLiveSmoothing(data_type)
        
        if alpha is None:
            alpha = self.quatAlpha
            
        # Handle both 1D and 2D input data
        new_data = np.asarray(new_data)
        
        # If input is 2D (e.g., 6x3 for 6 sets of Euler angles), process each row separately
        if new_data.ndim == 2:
            smoothed_result = np.zeros_like(new_data)
            for i in range(new_data.shape[0]):
                # Process each row (e.g., each set of Euler angles)
                smoothed_result[i] = self._smoothWithEMA(new_data[i], alpha, data_type)
            return smoothed_result
        
        # For 1D data, ensure it's at least 1D
        new_data = np.atleast_1d(new_data)
        
        # Get state for this data type
        state = self._live_smoothing_states[data_type]
        
        if state['ema_prev'] is None:
            # Initialize with first data point
            state['ema_prev'] = new_data.copy()
            return new_data.copy()
        
        # Apply EMA: smoothed = alpha * new + (1 - alpha) * prev
        smoothed = alpha * new_data + (1 - alpha) * state['ema_prev']
        state['ema_prev'] = smoothed.copy()
        
        return smoothed

    # * 1D Kalman filter applied to live incoming data
    def _smoothWithKalman(self, new_data, alpha=None, data_type='default'):
        """
        Apply 1D Kalman filter to live incoming data.
        
        Parameters:
            new_data: np.array of shape (n,) or (m, n) - new data point(s)
            alpha: controls noise ratio, uses self.quatAlpha if None
            data_type: str, identifier for data type ('raw_sensors', 'euler_angles', 'default')
            
        Returns:
            smoothed_data: np.array of same shape as new_data
        """
        self._initLiveSmoothing(data_type)
        
        if alpha is None:
            alpha = self.quatAlpha
            
        # Handle both 1D and 2D input data
        new_data = np.asarray(new_data)
        
        # If input is 2D (e.g., 6x3 for 6 sets of Euler angles), process each row separately
        if new_data.ndim == 2:
            smoothed_result = np.zeros_like(new_data)
            for i in range(new_data.shape[0]):
                # Process each row (e.g., each set of Euler angles)
                smoothed_result[i] = self._smoothWithKalman(new_data[i], alpha, data_type)
            return smoothed_result
        
        # For 1D data, ensure it's at least 1D
        new_data = np.atleast_1d(new_data)
        
        # Get state for this data type
        state = self._live_smoothing_states[data_type]
        
        # Process noise and measurement noise
        Q = (1 - alpha) * 0.1  # Process noise
        R = alpha * 0.1        # Measurement noise
        
        if state['kalman_state'] is None:
            # Initialize Kalman filter
            state['kalman_state'] = new_data.copy()
            state['kalman_covariance'] = np.ones_like(new_data)
            return new_data.copy()
        
        # Predict step
        predicted_state = state['kalman_state']
        predicted_covariance = state['kalman_covariance'] + Q
        
        # Update step
        kalman_gain = predicted_covariance / (predicted_covariance + R)
        state['kalman_state'] = predicted_state + kalman_gain * (new_data - predicted_state)
        state['kalman_covariance'] = (1 - kalman_gain) * predicted_covariance
        
        return state['kalman_state'].copy()

    # * Savitzky-Golay filter applied to live incoming data
    def _smoothWithSavgol(self, new_data, alpha=None, data_type='default'):
        """
        Apply Savitzky-Golay filter to live incoming data using a sliding buffer.
        
        Parameters:
            new_data: np.array of shape (n,) or (m, n) - new data point(s)  
            alpha: controls window size, uses self.quatAlpha if None
            data_type: str, identifier for data type ('raw_sensors', 'euler_angles', 'default')
            
        Returns:
            smoothed_data: np.array of same shape as new_data
        """
        self._initLiveSmoothing(data_type)
        
        if alpha is None:
            alpha = self.quatAlpha
            
        # Handle both 1D and 2D input data
        new_data = np.asarray(new_data)
        
        # If input is 2D (e.g., 6x3 for 6 sets of Euler angles), process each row separately
        if new_data.ndim == 2:
            smoothed_result = np.zeros_like(new_data)
            for i in range(new_data.shape[0]):
                # Process each row (e.g., each set of Euler angles)
                smoothed_result[i] = self._smoothWithSavgol(new_data[i], alpha, data_type)
            return smoothed_result
        
        # For 1D data, ensure it's at least 1D
        new_data = np.atleast_1d(new_data)
        
        # Get state for this data type
        state = self._live_smoothing_states[data_type]
        
        # Adjust buffer size based on alpha
        buffer_size = max(5, int((1 - alpha) * 20) + 5)
        if buffer_size % 2 == 0:
            buffer_size += 1  # Must be odd
        
        if state['savgol_buffer'] is None:
            # Initialize buffer - shape is (buffer_size, data_length)
            state['savgol_buffer_size'] = buffer_size
            state['savgol_buffer'] = np.zeros((buffer_size, len(new_data)))
            state['savgol_buffer'][0] = new_data
            return new_data.copy()
        
        # Update buffer size if needed
        if buffer_size != state['savgol_buffer_size'] or state['savgol_buffer'].shape[1] != len(new_data):
            old_buffer = state['savgol_buffer']
            state['savgol_buffer_size'] = buffer_size
            state['savgol_buffer'] = np.zeros((buffer_size, len(new_data)))
            # Copy as much old data as possible
            if old_buffer is not None and old_buffer.shape[1] == len(new_data):
                copy_size = min(buffer_size - 1, old_buffer.shape[0])
                if copy_size > 0:
                    state['savgol_buffer'][-copy_size:] = old_buffer[-copy_size:]
        
        # Add new data to buffer (shift and add)
        state['savgol_buffer'][:-1] = state['savgol_buffer'][1:]
        state['savgol_buffer'][-1] = new_data
        
        try:
            from scipy.signal import savgol_filter
            # Apply Savitzky-Golay filter to each column independently
            if state['savgol_buffer'].shape[0] >= 5:
                smoothed_result = np.zeros(len(new_data))
                polyorder = min(2, state['savgol_buffer'].shape[0] - 1)  # Ensure polyorder < window_length
                
                for i in range(len(new_data)):
                    column_data = state['savgol_buffer'][:, i]
                    # Apply Savgol filter with appropriate parameters
                    smoothed_data = savgol_filter(column_data, state['savgol_buffer'].shape[0], 
                                                polyorder=polyorder, mode='interp')
                    # Return the most recent (last) smoothed value
                    smoothed_result[i] = smoothed_data[-1]
                return smoothed_result
            else:
                # Not enough data yet, return EMA
                return self._smoothWithEMA(new_data, alpha, data_type)
        except Exception as e:
            print(f"Savgol filter failed: {e}, using EMA fallback")
            # Fallback to EMA
            return self._smoothWithEMA(new_data, alpha, data_type)

    # * Gaussian filter applied to live incoming data
    def _smoothWithGaussian(self, new_data, alpha=None, data_type='default'):
        """
        Apply Gaussian filter to live incoming data using a sliding buffer.
        
        Parameters:
            new_data: np.array of shape (n,) or (m, n) - new data point(s)
            alpha: controls smoothing strength, uses self.quatAlpha if None
            data_type: str, identifier for data type ('raw_sensors', 'euler_angles', 'default')
            
        Returns:
            smoothed_data: np.array of same shape as new_data
        """
        self._initLiveSmoothing(data_type)
        
        if alpha is None:
            alpha = self.quatAlpha
            
        # Handle both 1D and 2D input data
        new_data = np.asarray(new_data)
        
        # If input is 2D (e.g., 6x3 for 6 sets of Euler angles), process each row separately
        if new_data.ndim == 2:
            smoothed_result = np.zeros_like(new_data)
            for i in range(new_data.shape[0]):
                # Process each row (e.g., each set of Euler angles)
                smoothed_result[i] = self._smoothWithGaussian(new_data[i], alpha, data_type)
            return smoothed_result
        
        # For 1D data, ensure it's at least 1D
        new_data = np.atleast_1d(new_data)
        
        # Get state for this data type
        state = self._live_smoothing_states[data_type]
        
        # Buffer size and sigma based on alpha
        buffer_size = max(10, int((1 - alpha) * 30) + 5)
        sigma = (1 - alpha) * 3
        
        if state['gaussian_buffer'] is None:
            # Initialize buffer
            state['gaussian_buffer_size'] = buffer_size
            state['gaussian_buffer'] = np.zeros((buffer_size, len(new_data)))
            state['gaussian_buffer'][0] = new_data
            return new_data.copy()
        
        # Update buffer size if needed
        if buffer_size != state['gaussian_buffer_size'] or state['gaussian_buffer'].shape[1] != len(new_data):
            old_buffer = state['gaussian_buffer']
            state['gaussian_buffer_size'] = buffer_size
            state['gaussian_buffer'] = np.zeros((buffer_size, len(new_data)))
            if old_buffer is not None and old_buffer.shape[1] == len(new_data):
                copy_size = min(buffer_size - 1, old_buffer.shape[0])
                if copy_size > 0:
                    state['gaussian_buffer'][-copy_size:] = old_buffer[-copy_size:]
        
        # Add new data to buffer
        state['gaussian_buffer'][:-1] = state['gaussian_buffer'][1:]
        state['gaussian_buffer'][-1] = new_data
        
        try:
            from scipy.ndimage import gaussian_filter1d
            # Apply Gaussian filter to each column
            smoothed_column = np.zeros(len(new_data))
            for i in range(len(new_data)):
                column_data = state['gaussian_buffer'][:, i]
                smoothed_data = gaussian_filter1d(column_data, sigma=sigma)
                smoothed_column[i] = smoothed_data[-1]  # Most recent value
            return smoothed_column
        except ImportError:
            return self._smoothWithEMA(new_data, alpha, data_type)

    # * Median filter followed by EMA smoothing live incoming data
    def _smoothWithMedian(self, new_data, alpha=None, data_type='default'):
        """
        Apply median filter followed by EMA to live incoming data.
        
        Parameters:
            new_data: np.array of shape (n,) or (m, n) - new data point(s)
            alpha: controls filter parameters, uses self.quatAlpha if None
            data_type: str, identifier for data type ('raw_sensors', 'euler_angles', 'default')
            
        Returns:
            smoothed_data: np.array of same shape as new_data
        """
        self._initLiveSmoothing(data_type)
        
        if alpha is None:
            alpha = self.quatAlpha
            
        # Handle both 1D and 2D input data
        new_data = np.asarray(new_data)
        
        # If input is 2D (e.g., 6x3 for 6 sets of Euler angles), process each row separately
        if new_data.ndim == 2:
            smoothed_result = np.zeros_like(new_data)
            for i in range(new_data.shape[0]):
                # Process each row (e.g., each set of Euler angles)
                smoothed_result[i] = self._smoothWithMedian(new_data[i], alpha, data_type)
            return smoothed_result
        
        # For 1D data, ensure it's at least 1D
        new_data = np.atleast_1d(new_data)
        
        # Get state for this data type
        state = self._live_smoothing_states[data_type]
        
        # Buffer size based on alpha
        buffer_size = max(3, int((1 - alpha) * 15) + 3)
        if buffer_size % 2 == 0:
            buffer_size += 1
        
        if state['median_buffer'] is None:
            # Initialize buffer
            state['median_buffer_size'] = buffer_size
            state['median_buffer'] = np.zeros((buffer_size, len(new_data)))
            state['median_buffer'][0] = new_data
            return new_data.copy()
        
        # Update buffer size if needed
        if buffer_size != state['median_buffer_size'] or state['median_buffer'].shape[1] != len(new_data):
            old_buffer = state['median_buffer']
            state['median_buffer_size'] = buffer_size
            state['median_buffer'] = np.zeros((buffer_size, len(new_data)))
            if old_buffer is not None and old_buffer.shape[1] == len(new_data):
                copy_size = min(buffer_size - 1, old_buffer.shape[0])
                if copy_size > 0:
                    state['median_buffer'][-copy_size:] = old_buffer[-copy_size:]
        
        # Add new data to buffer
        state['median_buffer'][:-1] = state['median_buffer'][1:]
        state['median_buffer'][-1] = new_data
        
        try:
            # Apply median filter to each column
            median_filtered = np.zeros(len(new_data))
            for i in range(len(new_data)):
                column_data = state['median_buffer'][:, i]
                median_filtered[i] = np.median(column_data)
            
            # Then apply EMA to the median-filtered result
            return self._smoothWithEMA(median_filtered, alpha, data_type)
        except Exception:
            return self._smoothWithEMA(new_data, alpha, data_type)

    # * General method to apply selected live smoothing method
    def _applyLiveSmoothing(self, new_data, method=None, alpha=None, data_type='default'):
        """
        Apply the specified smoothing method to live incoming data.
        
        Parameters:
            new_data: np.array of shape (n,) or (m, n) - new data point(s)
            method: str, one of ['ema', 'kalman', 'savgol', 'gaussian', 'median'] 
                   or None to use self.quatSmoothingMethod
            alpha: smoothing parameter or None to use self.quatAlpha
            data_type: str, identifier for data type ('raw_sensors', 'euler_angles', 'default')
            
        Returns:
            smoothed_data: np.array of same shape as new_data
        """
        if method is None:
            method = self.quatSmoothingMethod
            
        if method == 'ema':
            return self._smoothWithEMA(new_data, alpha, data_type)
        elif method == 'kalman':
            return self._smoothWithKalman(new_data, alpha, data_type)
        elif method == 'savgol':
            return self._smoothWithSavgol(new_data, alpha, data_type)
        elif method == 'gaussian':
            return self._smoothWithGaussian(new_data, alpha, data_type)
        elif method == 'median':
            return self._smoothWithMedian(new_data, alpha, data_type)
        else:
            print(f"Warning: Unknown smoothing method '{method}', using EMA")
            return self._smoothWithEMA(new_data, alpha, data_type)

# endregion

# region CSV FILE READING
    # --------------------------------------------------------
    # ------------------- CSV FILE READING -------------------
    # --------------------------------------------------------

    # * Read calibration data from CSV and return samples and timestamps
    def _readCalibrationData(self, filename):
        flatSamples, flatTimes = [], []
        rightSamples, rightTimes = [], []
        leftSamples, leftTimes = [], []
        upsideDownSamples, upsideDownTimes = [], []

        with open(filename, mode='r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                name = row["Type"]
                t = float(row["Timestamp"])
                sample = np.array([float(row[f"Val{i}"]) for i in range(len(row) - 2)])
                if name == "flat":
                    flatSamples.append(sample)
                    flatTimes.append(t)
                elif name == "right":
                    rightSamples.append(sample)
                    rightTimes.append(t)
                elif name == "left":
                    leftSamples.append(sample)
                    leftTimes.append(t)
                elif name == "upside_down":
                    upsideDownSamples.append(sample)
                    upsideDownTimes.append(t)

        # Convert to numpy arrays
        flatSamples, flatTimes = np.array(flatSamples), np.array(flatTimes)
        rightSamples, rightTimes = np.array(rightSamples), np.array(rightTimes)
        leftSamples, leftTimes = np.array(leftSamples), np.array(leftTimes)
        upsideDownSamples, upsideDownTimes = np.array(upsideDownSamples), np.array(upsideDownTimes)

        return flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes

    # * Read palm motion data from CSV and return samples, timestamps, sample rate, and sensor arrays
    def _readPalmMotionData(self, filename):
        """
        Read palm motion data from current_simulation_data.csv file format.
        This function extracts the unsmoothed sensor data from the CSV file
        generated by saveSmoothedDataToCSV().
        
        Args:
            filename: Path to current_simulation_data.csv file
            
        Returns:
            samples: Combined unsmoothed sensor data (n, 9) - accel, gyro, mag
            times: Time array (n,)
            sample_rate: Calculated sample rate
            palm_accels: Unsmoothed accelerometer data (n, 3)
            palm_gyros: Unsmoothed gyroscope data (n, 3) 
            palm_mags: Unsmoothed magnetometer data (n, 3)
        """
        import csv
        from scipy.spatial.transform import Rotation as R
        
        print(f"Reading palm motion data from: {filename}")
        
        # Read metadata and data from CSV
        metadata = {}
        data_rows = []
        headers = None
        reading_data = False
        
        with open(filename, 'r') as csvfile:
            reader = csv.reader(csvfile)
            
            for row in reader:
                if not row:  # Skip empty rows
                    continue
                    
                if row[0].startswith('#'):
                    # Parse metadata
                    if ':' in row[0]:
                        key_value = row[0][1:].strip().split(':', 1)
                        if len(key_value) == 2:
                            key, value = key_value
                            metadata[key.strip()] = value.strip()
                elif not reading_data and row[0] == 'Time_Frames':
                    # This is the header row
                    headers = row
                    reading_data = True
                elif reading_data:
                    # This is a data row
                    try:
                        data_rows.append([float(x) if x != '' and not (x.lower() == 'nan') else np.nan for x in row])
                    except ValueError:
                        continue  # Skip invalid rows
        
        if not data_rows or not headers:
            raise ValueError("No valid data found in CSV file")
        
        # Convert to numpy array
        data_array = np.array(data_rows)
        print(f"Loaded data shape: {data_array.shape}")
        
        # Extract data columns based on headers
        col_indices = {header: i for i, header in enumerate(headers)}
        
        # Extract time array (use Time_Frames as primary time reference)
        times = data_array[:, col_indices['Time_Frames']]
        
        # Extract unsmoothed sensor data columns
        unsmooth_accel_cols = ['Unsmooth_Accel_X', 'Unsmooth_Accel_Y', 'Unsmooth_Accel_Z']
        unsmooth_gyro_cols = ['Unsmooth_Gyro_X', 'Unsmooth_Gyro_Y', 'Unsmooth_Gyro_Z']
        unsmooth_mag_cols = ['Unsmooth_Mag_X', 'Unsmooth_Mag_Y', 'Unsmooth_Mag_Z']
        
        # Get unsmoothed sensor data
        palm_accels = data_array[:, [col_indices[col] for col in unsmooth_accel_cols]]
        palm_gyros = data_array[:, [col_indices[col] for col in unsmooth_gyro_cols]]
        palm_mags = data_array[:, [col_indices[col] for col in unsmooth_mag_cols]]
        
        # Combine into samples array (9 columns: 3 accel + 3 gyro + 3 mag)
        samples = np.hstack([palm_accels, palm_gyros, palm_mags])
        
        # Remove rows with NaN values
        valid_rows = ~np.isnan(samples).any(axis=1)
        times = times[valid_rows]
        samples = samples[valid_rows]
        palm_accels = palm_accels[valid_rows]
        palm_gyros = palm_gyros[valid_rows]
        palm_mags = palm_mags[valid_rows]
        
        print(f"Valid data points: {len(times)}")
        print(f"Time range: {times[0]:.3f}s to {times[-1]:.3f}s")
        
        # Calculate sample rate from metadata or data
        if 'Sample Rate' in metadata:
            sample_rate = float(metadata['Sample Rate'].replace(' Hz', ''))
            print(f"Sample rate from metadata: {sample_rate:.1f} Hz")
        else:
            # Calculate from time differences
            dt_samples = np.diff(times)
            avg_dt = np.mean(dt_samples[dt_samples > 0])  # Exclude zero or negative dts
            sample_rate = 1.0 / avg_dt if avg_dt > 0 else 100.0  # Default fallback
            print(f"Calculated sample rate: {sample_rate:.1f} Hz")
        
        print(f"Data loaded successfully:")
        print(f"  - Duration: {times[-1] - times[0]:.2f} seconds")
        print(f"  - Samples: {len(times)}")
        print(f"  - Sensor data shape: {samples.shape}")
        
        return samples, times, sample_rate, palm_accels, palm_gyros, palm_mags

# endregion

# region STATIC RAW CALIBRATION DATA SMOOTHING
    # ---------------------------------------------------------
    # --------- STATIC RAW CALIBRATION DATA SMOOTHING ---------
    # ---------------------------------------------------------
    # * Based on the smoothing methods and alphas selected, smooth the calibration data samples
    def _smoothCalibrationData(self, flatSamples, rightSamples, leftSamples, upsideDownSamples):
        if self.rawSmoothingMethod == 'ema':
            flatSamples = self._splitAndSmoothEMA(flatSamples)
            rightSamples = self._splitAndSmoothEMA(rightSamples)
            leftSamples = self._splitAndSmoothEMA(leftSamples)
            upsideDownSamples = self._splitAndSmoothEMA(upsideDownSamples)
        elif self.rawSmoothingMethod == 'kalman':
            flatSamples = self._splitAndSmoothKalman(flatSamples)
            rightSamples = self._splitAndSmoothKalman(rightSamples)
            leftSamples = self._splitAndSmoothKalman(leftSamples)
            upsideDownSamples = self._splitAndSmoothKalman(upsideDownSamples)
        elif self.rawSmoothingMethod == 'savgol':
            flatSamples = self._splitAndSmoothSavgol(flatSamples)
            rightSamples = self._splitAndSmoothSavgol(rightSamples)
            leftSamples = self._splitAndSmoothSavgol(leftSamples)
            upsideDownSamples = self._splitAndSmoothSavgol(upsideDownSamples)
        elif self.rawSmoothingMethod == 'gaussian':
            flatSamples = self._splitAndSmoothGaussian(flatSamples)
            rightSamples = self._splitAndSmoothGaussian(rightSamples)
            leftSamples = self._splitAndSmoothGaussian(leftSamples)
            upsideDownSamples = self._splitAndSmoothGaussian(upsideDownSamples)
        elif self.rawSmoothingMethod == 'median':
            flatSamples = self._splitAndSmoothMedian(flatSamples)
            rightSamples = self._splitAndSmoothMedian(rightSamples)
            leftSamples = self._splitAndSmoothMedian(leftSamples)
            upsideDownSamples = self._splitAndSmoothMedian(upsideDownSamples)

        return flatSamples, rightSamples, leftSamples, upsideDownSamples

    # * Based on the smoothing methods and alphas selected, smooth the motion data samples
    def _smoothMotionData(self, data):
        if self.rawSmoothingMethod == 'ema':
            return self._splitAndSmoothEMA(data)
        elif self.rawSmoothingMethod == 'kalman':
            return self._splitAndSmoothKalman(data)
        elif self.rawSmoothingMethod == 'savgol':
            return self._splitAndSmoothSavgol(data)
        elif self.rawSmoothingMethod == 'gaussian':
            return self._splitAndSmoothGaussian(data)
        elif self.rawSmoothingMethod == 'median':
            return self._splitAndSmoothMedian(data)
        else:
            return data

    # * Split data into individual sensor arrays
    def _splitData(self, data):
        """Split data into individual sensor arrays"""
        P = data[:, :9]  # Cut out first 9 columns (palm values)

        accel = P[:, 0:3] # Slice first 3 columns for accelerometer
        gyro = P[:, 3:6]  # Slice next 3 columns for gyroscope
        mag = P[:, 6:9]   # Slice last 3 columns for magnetometer
        
        return accel, gyro, mag # shapes : (n,3), (n,3), (n,3) [n = number of samples taken]

    # * Split data into sensors and apply EMA smoothing
    def _splitAndSmoothEMA(self, data):
        accel, gyro, mag = self._splitData(data)

        accel_smooth = self._smoothEMA(accel, self.accelAlpha)
        gyro_smooth = self._smoothEMA(gyro, self.gyroAlpha)
        mag_smooth = self._smoothEMA(mag, self.magAlpha)
        return np.column_stack((accel_smooth, gyro_smooth, mag_smooth))
    
    # * Split data into sensors and apply Kalman filter smoothing
    def _splitAndSmoothKalman(self, data):
        accel, gyro, mag = self._splitData(data)
        accel_smooth = self._smoothKalman(accel, self.accelAlpha)
        gyro_smooth = self._smoothKalman(gyro, self.gyroAlpha)
        mag_smooth = self._smoothKalman(mag, self.magAlpha)
        return np.column_stack((accel_smooth, gyro_smooth, mag_smooth))
    
    # * Split data into sensors and apply Savitzky-Golay filter smoothing
    def _splitAndSmoothSavgol(self, data):
        accel, gyro, mag = self._splitData(data)
        accel_smooth = self._smoothSavgol(accel, self.accelAlpha)
        gyro_smooth = self._smoothSavgol(gyro, self.gyroAlpha)
        mag_smooth = self._smoothSavgol(mag, self.magAlpha)
        return np.column_stack((accel_smooth, gyro_smooth, mag_smooth))
    
    # * Split data into sensors and apply Gaussian filter smoothing
    def _splitAndSmoothGaussian(self, data):
        accel, gyro, mag = self._splitData(data)
        accel_smooth = self._smoothGaussian(accel, self.accelAlpha)
        gyro_smooth = self._smoothGaussian(gyro, self.gyroAlpha)
        mag_smooth = self._smoothGaussian(mag, self.magAlpha)
        return np.column_stack((accel_smooth, gyro_smooth, mag_smooth))
    
    # * Split data into sensors and apply Median filter smoothing
    def _splitAndSmoothMedian(self, data):
        accel, gyro, mag = self._splitData(data)
        accel_smooth = self._smoothMedian(accel, self.accelAlpha)
        gyro_smooth = self._smoothMedian(gyro, self.gyroAlpha)
        mag_smooth = self._smoothMedian(mag, self.magAlpha)
        return np.column_stack((accel_smooth, gyro_smooth, mag_smooth))

    # * Exponential Moving Average smoothing on array of data
    def _smoothEMA(self, data, alpha):
        smoothed = np.zeros_like(data)
        smoothed[0] = data[0]
        for t in range(1, len(data)):
            smoothed[t] = alpha * data[t] + (1 - alpha) * smoothed[t-1]
        return smoothed
    
    # * Simple 1D Kalman filter smoothing on array of data
    def _smoothKalman(self, data, alpha):
        smoothed = np.zeros_like(data)
        Q = (1 - alpha) * 0.1
        R = alpha * 0.1
        
        x = data[0]
        P = 1.0
        smoothed[0] = x
        
        for t in range(1, len(data)):
            P = P + Q
            K = P / (P + R)
            x = x + K * (data[t] - x)
            P = (1 - K) * P
            smoothed[t] = x
            
        return smoothed
    
    # * Savitzky-Golay filter smoothing on array of data
    def _smoothSavgol(self, data, alpha):
        from scipy.signal import savgol_filter
        
        # Ensure window length is appropriate for the data size
        data_length = len(data)
        if data_length < 5:
            # If data is too small, fall back to EMA
            return self._smoothEMA(data, alpha)
        
        # Calculate window length with proper bounds
        max_window = min(data_length - 1, data_length // 3)  # Use at most 1/3 of data length
        window_length = max(3, min(int(alpha * 20) + 3, max_window))  # Reduced multiplier from 50 to 20
        
        # Ensure odd window length
        if window_length % 2 == 0:
            window_length += 1
            
        # Final safety check
        if window_length >= data_length:
            window_length = data_length - 2 if data_length > 2 else 3
            if window_length % 2 == 0:
                window_length -= 1
        
        poly_order = min(3, window_length - 1)
        
        try:
            # For multidimensional data, process each axis independently
            if data.ndim > 1:
                smoothed_data = np.zeros_like(data)
                for axis in range(data.shape[1]):
                    axis_data = data[:, axis]
                    smoothed_data[:, axis] = savgol_filter(axis_data, window_length, poly_order)
                return smoothed_data
            else:
                return savgol_filter(data, window_length, poly_order)
        except ValueError as e:
            # Debug: Print more detailed error info
            print(f"Savgol filter failed:")
            print(f"  Data length: {data_length}")
            print(f"  Data shape: {data.shape}")
            print(f"  Window length: {window_length}")
            print(f"  Poly order: {poly_order}")
            print(f"  Alpha: {alpha}")
            print(f"  Error: {e}")
            print(f"  Using EMA fallback")
            return self._smoothEMA(data, alpha)
    
    # * Gaussian filter smoothing on array of data
    def _smoothGaussian(self, data, alpha):
        from scipy.ndimage import gaussian_filter1d
        sigma = alpha * 5
        return gaussian_filter1d(data, sigma)
    
    # * Median filter followed by EMA smoothing on array of data
    def _smoothMedian(self, data, alpha):
        from scipy.signal import medfilt
        kernel_size = max(3, int(alpha * 20) + 1)
        if kernel_size % 2 == 0:
            kernel_size += 1
        median_filtered = medfilt(data, kernel_size)
        
        # Apply EMA to median filtered data
        smoothed = np.zeros_like(median_filtered)
        ema_alpha = 0.1
        smoothed[0] = median_filtered[0]
        for t in range(1, len(median_filtered)):
            smoothed[t] = ema_alpha * median_filtered[t] + (1 - ema_alpha) * smoothed[t-1]
        return smoothed

# endregion

# region PARAMETER TUNING FUNCTIONS
    # --------------------------------------------------------
    # -------------- PARAMETER TUNING FUNCTIONS --------------
    # --------------------------------------------------------

    # * Calibrate raw motion data with interactive smoothing parameter tuning; set parameters for class
    def calibrateRawMotionData(self, filename):
        samples, times, sample_rate, acc_data, gyro_data, mag_data = self._readPalmMotionData(filename)

        def apply_smoothing_to_sensor_data(data, alpha, method='ema', window_size=5, poly_order=None):
            """
            Apply different smoothing methods to multi-axis sensor data
            Args:
                data: numpy array of shape (n_samples, 3) for X, Y, Z axes
                alpha: smoothing parameter (interpretation depends on method)
                method: smoothing method ('ema', 'kalman', 'savgol', 'gaussian', 'median')
                window_size: window size for applicable methods
                poly_order: polynomial order for Savgol (optional)
            Returns:
                smoothed_data: numpy array of same shape as input
            """
            smoothed_data = np.zeros_like(data)

            # Apply smoothing to each axis independently
            for axis in range(3):  # X, Y, Z axes
                axis_data = data[:, axis]

                if method == 'ema':
                    # Exponential Moving Average
                    smoothed_data[0, axis] = axis_data[0]
                    for t in range(1, len(axis_data)):
                        smoothed_data[t, axis] = alpha * axis_data[t] + (1 - alpha) * smoothed_data[t-1, axis]

                elif method == 'kalman':
                    # Simple 1D Kalman filter
                    Q = (1 - alpha) * 0.1  # Process noise
                    R = alpha * 0.1         # Measurement noise

                    x = axis_data[0]  # Initial state
                    P = 1.0           # Initial error covariance

                    smoothed_data[0, axis] = x

                    for t in range(1, len(axis_data)):
                        # Predict
                        P = P + Q

                        # Update
                        K = P / (P + R)  # Kalman gain
                        x = x + K * (axis_data[t] - x)
                        P = (1 - K) * P

                        smoothed_data[t, axis] = x

                elif method == 'savgol':
                    # Savitzky-Golay filter
                    try:
                        window_length = window_size if window_size is not None else max(3, min(int(alpha * 50) + 1, len(axis_data) // 2))
                        window_length = int(window_length)
                        if window_length % 2 == 0:
                            window_length += 1
                        # Ensure window length is valid
                        if window_length >= len(axis_data):
                            window_length = len(axis_data) - 1
                            if window_length % 2 == 0:
                                window_length -= 1
                        window_length = max(3, window_length)

                        if poly_order is None:
                            poly = min(3, window_length - 1)
                        else:
                            poly = int(poly_order)
                            poly = max(0, min(poly, window_length - 1))

                        smoothed_data[:, axis] = savgol_filter(axis_data, window_length, poly)
                    except Exception as e:
                        print(f"Savgol filter error: {e}, using EMA fallback")
                        # Fallback to EMA
                        smoothed_data[0, axis] = axis_data[0]
                        for t in range(1, len(axis_data)):
                            smoothed_data[t, axis] = alpha * axis_data[t] + (1 - alpha) * smoothed_data[t-1, axis]

                elif method == 'gaussian':
                    # Gaussian filter
                    sigma = alpha * 5  # Convert alpha to sigma
                    smoothed_data[:, axis] = ndimage.gaussian_filter1d(axis_data, sigma)

                elif method == 'median':
                    # Median filter followed by EMA
                    try:
                        kernel_size = max(3, int(alpha * 20) + 1)
                        if kernel_size % 2 == 0:
                            kernel_size += 1
                        # Ensure kernel size is valid
                        kernel_size = min(kernel_size, len(axis_data))
                        if kernel_size % 2 == 0:
                            kernel_size -= 1
                        kernel_size = max(3, kernel_size)

                        median_filtered = medfilt(axis_data, kernel_size)

                        # Apply EMA to median filtered data
                        ema_alpha = 0.1
                        smoothed_data[0, axis] = median_filtered[0]
                        for t in range(1, len(median_filtered)):
                            smoothed_data[t, axis] = ema_alpha * median_filtered[t] + (1 - ema_alpha) * smoothed_data[t-1, axis]
                    except Exception as e:
                        print(f"Median filter error: {e}, using EMA fallback")
                        # Fallback to EMA
                        smoothed_data[0, axis] = axis_data[0]
                        for t in range(1, len(axis_data)):
                            smoothed_data[t, axis] = alpha * axis_data[t] + (1 - alpha) * smoothed_data[t-1, axis]

                else:
                    # Default to EMA if method not recognized
                    smoothed_data[0, axis] = axis_data[0]
                    for t in range(1, len(axis_data)):
                        smoothed_data[t, axis] = alpha * axis_data[t] + (1 - alpha) * smoothed_data[t-1, axis]

            return smoothed_data

        # Create interactive plot
        print("Creating interactive plot...")

        fig, axes = plt.subplots(3, 3, figsize=(15, 10))

        # Initial smoothing parameters
        initial_acc_alpha = 0.1
        initial_gyro_alpha = 0.1
        initial_mag_alpha = 0.1
        initial_method = 'ema'

        # Apply initial smoothing
        acc_smoothed = apply_smoothing_to_sensor_data(acc_data, initial_acc_alpha, initial_method)
        gyro_smoothed = apply_smoothing_to_sensor_data(gyro_data, initial_gyro_alpha, initial_method)
        mag_smoothed = apply_smoothing_to_sensor_data(mag_data, initial_mag_alpha, initial_method)

        # Create plot lines for raw and smoothed data
        plot_lines_raw = []
        plot_lines_smooth = []

        # Sensor data organization: columns=sensors, rows=axes
        sensor_data = [acc_data, gyro_data, mag_data]
        sensor_smoothed = [acc_smoothed, gyro_smoothed, mag_smoothed]
        sensor_names = ['Accelerometer', 'Gyroscope', 'Magnetometer']
        sensor_units = ['Acceleration (g)', 'Angular Velocity (deg/s)', 'Magnetic Field (µT)']
        axis_names = ['X', 'Y', 'Z']
        colors = ['red', 'green', 'blue']

        for col in range(3):  # Sensor type (columns)
            for row in range(3):  # Axis (rows)
                ax = axes[row, col]

                # Plot raw data with much lower alpha (fainter)
                line_raw, = ax.plot(times, sensor_data[col][:, row], 
                                  color=colors[row], linewidth=1, alpha=0.15, 
                                  label=f'Raw {axis_names[row]}')

                # Plot smoothed data
                line_smooth, = ax.plot(times, sensor_smoothed[col][:, row], 
                                     color=colors[row], linewidth=2, 
                                     label=f'Smoothed {axis_names[row]}')

                plot_lines_raw.append(line_raw)
                plot_lines_smooth.append(line_smooth)

                ax.set_title(f'{sensor_names[col]} {axis_names[row]}')
                ax.set_xlabel('Time (s)')
                ax.set_ylabel(sensor_units[col])
                ax.grid(True, alpha=0.3)
                ax.legend()

        plt.tight_layout(pad=2.0)

        # Add controls - make room for sliders and controls
        plt.subplots_adjust(bottom=0.25, hspace=0.4, wspace=0.3)

        # Accelerometer controls
        ax_acc_slider = plt.axes([0.1, 0.15, 0.2, 0.03])
        acc_slider = Slider(ax_acc_slider, 'Acc Alpha', 0.01, 1.0, valinit=initial_acc_alpha, valstep=0.01)

        # Gyroscope controls  
        ax_gyro_slider = plt.axes([0.4, 0.15, 0.2, 0.03])
        gyro_slider = Slider(ax_gyro_slider, 'Gyro Alpha', 0.01, 1.0, valinit=initial_gyro_alpha, valstep=0.01)

        # Magnetometer controls
        ax_mag_slider = plt.axes([0.7, 0.15, 0.2, 0.03])
        mag_slider = Slider(ax_mag_slider, 'Mag Alpha', 0.01, 1.0, valinit=initial_mag_alpha, valstep=0.01)

        # Smoothing method selection
        ax_method_radio = plt.axes([0.1, 0.02, 0.6, 0.08])
        smoothing_methods = ['ema', 'kalman', 'savgol', 'gaussian', 'median']
        method_radio = RadioButtons(ax_method_radio, smoothing_methods, active=0)

        # Apply Settings button
        ax_apply_button = plt.axes([0.75, 0.05, 0.2, 0.04])
        apply_button = Button(ax_apply_button, 'Apply Settings')

        # Track current method
        current_method_state = {'method': 'ema'}

        def update_plots(val=None):
            """Update all plots with new smoothing parameters"""
            current_method = current_method_state['method']

            # Get current slider values
            acc_alpha = acc_slider.val
            gyro_alpha = gyro_slider.val
            mag_alpha = mag_slider.val

            try:
                # Apply smoothing with current parameters
                acc_smooth_new = apply_smoothing_to_sensor_data(acc_data, acc_alpha, current_method)
                gyro_smooth_new = apply_smoothing_to_sensor_data(gyro_data, gyro_alpha, current_method)
                mag_smooth_new = apply_smoothing_to_sensor_data(mag_data, mag_alpha, current_method)

                # Update plot data
                sensor_smooth_new = [acc_smooth_new, gyro_smooth_new, mag_smooth_new]

                line_idx = 0
                for col in range(3):  # Sensor type (columns)
                    for row in range(3):  # Axis (rows)
                        # Update smoothed line
                        plot_lines_smooth[line_idx].set_ydata(sensor_smooth_new[col][:, row])
                        line_idx += 1

                # Redraw
                fig.canvas.draw_idle()
            except Exception as e:
                print(f"Error updating plots: {e}")

        def method_changed(label):
            """Handle smoothing method change"""
            current_method_state['method'] = label
            update_plots()

        def apply_settings(event):
            """Save current smoothing settings to Hand instance variables"""
            # Get current values from sliders and method selection
            self.accelAlpha = acc_slider.val
            self.gyroAlpha = gyro_slider.val
            self.magAlpha = mag_slider.val
            self.rawSmoothingMethod = current_method_state['method']

            print(f"\n=== RAW SENSOR SMOOTHING SETTINGS APPLIED ===")
            print(f"Accelerometer Alpha: {self.accelAlpha:.3f}")
            print(f"Gyroscope Alpha: {self.gyroAlpha:.3f}")
            print(f"Magnetometer Alpha: {self.magAlpha:.3f}")
            print(f"Smoothing Method: {self.rawSmoothingMethod}")
            print("Settings saved to Hand instance variables.")

            # Update button color to indicate settings were applied
            ax_apply_button.set_facecolor('lightgreen')
            fig.canvas.draw()

            # Close the plot after a short delay to show the green button
            import threading
            def close_plot():
                import time
                time.sleep(0.5)  # Brief delay to show the green button
                plt.close(fig)

            threading.Thread(target=close_plot, daemon=True).start()

        # Connect callbacks
        acc_slider.on_changed(update_plots)
        gyro_slider.on_changed(update_plots)
        mag_slider.on_changed(update_plots)
        method_radio.on_clicked(method_changed)
        apply_button.on_clicked(apply_settings)

    def tune_savgol_raw(self, filename):
        """
        Interactive Savitzky-Golay tuner for raw palm sensor data (accelerometer, gyro, magnetometer).
        Adjust window length and polynomial order per sensor type and preview results.

        Saves chosen parameters to self.raw_savgol_params = {
            'accel': {'window': w, 'poly': p},
            'gyro': {'window': w, 'poly': p},
            'mag': {'window': w, 'poly': p}
        }
        """
        from scipy.signal import savgol_filter

        samples, times, sample_rate, acc_data, gyro_data, mag_data = self._readPalmMotionData(filename)

        # defaults
        init_win = 11
        init_poly = 2

        fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        plt.subplots_adjust(bottom=0.25)

        # plot raw data (each axis) and smoothed lines
        raw_lines = []
        smooth_lines = []
        titles = ['Accelerometer (g)', 'Gyroscope (deg/s)', 'Magnetometer (µT)']
        data_sets = [acc_data, gyro_data, mag_data]

        for i, ax in enumerate(axes):
            ds = data_sets[i]
            ax.plot(times, ds[:, 0], color='r', alpha=0.2)
            ax.plot(times, ds[:, 1], color='g', alpha=0.2)
            ax.plot(times, ds[:, 2], color='b', alpha=0.2)

            l_r, = ax.plot(times, ds[:, 0], color='r', linewidth=2, label='X (smoothed)')
            l_g, = ax.plot(times, ds[:, 1], color='g', linewidth=2, label='Y (smoothed)')
            l_b, = ax.plot(times, ds[:, 2], color='b', linewidth=2, label='Z (smoothed)')
            smooth_lines.append((l_r, l_g, l_b))

            ax.set_ylabel(titles[i])
            ax.grid(True, alpha=0.3)
            ax.legend()

        axes[-1].set_xlabel('Time (s)')

        # Slider axes
        ax_win_acc = plt.axes([0.12, 0.12, 0.3, 0.03])
        ax_poly_acc = plt.axes([0.12, 0.08, 0.3, 0.03])

        ax_win_gyro = plt.axes([0.55, 0.12, 0.3, 0.03])
        ax_poly_gyro = plt.axes([0.55, 0.08, 0.3, 0.03])

        ax_win_mag = plt.axes([0.12, 0.03, 0.3, 0.03])
        ax_poly_mag = plt.axes([0.55, 0.03, 0.3, 0.03])

        win_acc_slider = Slider(ax_win_acc, 'Acc Win', 3, min(201, max(3, len(times)-1)), valinit=init_win, valstep=2)
        poly_acc_slider = Slider(ax_poly_acc, 'Acc Poly', 0, 10, valinit=init_poly, valstep=1)

        win_gyro_slider = Slider(ax_win_gyro, 'Gyro Win', 3, min(201, max(3, len(times)-1)), valinit=init_win, valstep=2)
        poly_gyro_slider = Slider(ax_poly_gyro, 'Gyro Poly', 0, 10, valinit=init_poly, valstep=1)

        win_mag_slider = Slider(ax_win_mag, 'Mag Win', 3, min(201, max(3, len(times)-1)), valinit=init_win, valstep=2)
        poly_mag_slider = Slider(ax_poly_mag, 'Mag Poly', 0, 10, valinit=init_poly, valstep=1)

        apply_ax = plt.axes([0.86, 0.02, 0.12, 0.05])
        apply_btn = Button(apply_ax, 'Apply')

        def update(_=None):
            try:
                # accel
                w_a = int(win_acc_slider.val)
                if w_a % 2 == 0:
                    w_a += 1
                p_a = int(poly_acc_slider.val)
                p_a = min(p_a, w_a-1)

                # gyro
                w_g = int(win_gyro_slider.val)
                if w_g % 2 == 0:
                    w_g += 1
                p_g = int(poly_gyro_slider.val)
                p_g = min(p_g, w_g-1)

                # mag
                w_m = int(win_mag_slider.val)
                if w_m % 2 == 0:
                    w_m += 1
                p_m = int(poly_mag_slider.val)
                p_m = min(p_m, w_m-1)

                # compute smoothed for each
                a_s = np.zeros_like(acc_data)
                g_s = np.zeros_like(gyro_data)
                m_s = np.zeros_like(mag_data)

                for ax_i in range(3):
                    a_s[:, ax_i] = savgol_filter(acc_data[:, ax_i], w_a, p_a) if len(acc_data) >= w_a else acc_data[:, ax_i]
                    g_s[:, ax_i] = savgol_filter(gyro_data[:, ax_i], w_g, p_g) if len(gyro_data) >= w_g else gyro_data[:, ax_i]
                    m_s[:, ax_i] = savgol_filter(mag_data[:, ax_i], w_m, p_m) if len(mag_data) >= w_m else mag_data[:, ax_i]

                # update plot lines
                for i, (lr, lg, lb) in enumerate(smooth_lines):
                    if i == 0:
                        lr.set_ydata(a_s[:, 0]); lg.set_ydata(a_s[:, 1]); lb.set_ydata(a_s[:, 2])
                    elif i == 1:
                        lr.set_ydata(g_s[:, 0]); lg.set_ydata(g_s[:, 1]); lb.set_ydata(g_s[:, 2])
                    else:
                        lr.set_ydata(m_s[:, 0]); lg.set_ydata(m_s[:, 1]); lb.set_ydata(m_s[:, 2])

                fig.canvas.draw_idle()
            except Exception as e:
                print(f"Savgol update error: {e}")

        def apply_settings(event):
            # Save to instance variables
            w_a = int(win_acc_slider.val); p_a = int(poly_acc_slider.val)
            if w_a % 2 == 0: w_a += 1
            p_a = min(p_a, w_a-1)

            w_g = int(win_gyro_slider.val); p_g = int(poly_gyro_slider.val)
            if w_g % 2 == 0: w_g += 1
            p_g = min(p_g, w_g-1)

            w_m = int(win_mag_slider.val); p_m = int(poly_mag_slider.val)
            if w_m % 2 == 0: w_m += 1
            p_m = min(p_m, w_m-1)

            self.raw_savgol_params = {
                'accel': {'window': w_a, 'poly': p_a},
                'gyro': {'window': w_g, 'poly': p_g},
                'mag': {'window': w_m, 'poly': p_m}
            }
            print("Saved raw Savitzky-Golay parameters:", self.raw_savgol_params)
            apply_ax.set_facecolor('lightgreen')
            fig.canvas.draw()

        # connect
        win_acc_slider.on_changed(update)
        poly_acc_slider.on_changed(update)
        win_gyro_slider.on_changed(update)
        poly_gyro_slider.on_changed(update)
        win_mag_slider.on_changed(update)
        poly_mag_slider.on_changed(update)
        apply_btn.on_clicked(apply_settings)

        update()
        plt.show()

    def tune_savgol_euler(self, csv_filename):
        """
        Interactive Savitzky-Golay tuner for Euler angles derived from quaternion processing.
        Adjust window length and polynomial order (applied to each Euler axis) and preview results.

        Saves chosen parameters to self.euler_savgol_params = {'window': w, 'poly': p}
        """
        from scipy.signal import savgol_filter
        # Process data with current beta to produce Euler angles (calibrated if available)
        import time

        samples, times, sample_rate, palm_accels, palm_gyros, palm_mags = self._readPalmMotionData(csv_filename)

        # Ensure calibration loaded
        if not self.calibrated:
            try:
                self._calibrateFromCSV(r"palm_calibration.csv")
            except Exception:
                pass

        # Process samples with current beta
        self._reset_filters()
        self.betaTestQuaternions = []
        self._processSamples(samples, times)
        quats = np.array(self.betaTestQuaternions)

        if quats.size == 0:
            print("No quaternion output produced; aborting Euler SavGol tuner.")
            return

        rotations = R.from_quat(quats)
        eulers = rotations.as_euler('YZX', degrees=True)

        # If calibrated, transform to calibrated frame
        if self.calibrated:
            calib_quats = []
            for q in quats:
                calib_rot = self.palmQuat_Calibrated_RotObj_inv * R.from_quat(q)
                calib_quats.append(calib_rot.as_quat())
            calib_quats = np.array(calib_quats)
            calib_eulers = R.from_quat(calib_quats).as_euler('YZX', degrees=True)
        else:
            calib_eulers = eulers.copy()

        times = np.array(times)

        # Interactive plot
        fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        plt.subplots_adjust(bottom=0.25)

        lines = []
        labels = ['Yaw (Z)', 'Pitch (Y)', 'Roll (X)']
        colors = ['r', 'g', 'b']
        for i, ax in enumerate(axes):
            ax.plot(times, calib_eulers[:, i], color=colors[i], alpha=0.2, label='raw')
            l, = ax.plot(times, calib_eulers[:, i], color=colors[i], linewidth=2, label='smoothed')
            lines.append(l)
            ax.set_ylabel(labels[i])
            ax.grid(True, alpha=0.3)

        axes[-1].set_xlabel('Time (s)')

        # sliders
        ax_win = plt.axes([0.12, 0.12, 0.6, 0.03])
        ax_poly = plt.axes([0.12, 0.08, 0.6, 0.03])
        win_slider = Slider(ax_win, 'Window', 3, min(401, max(3, len(times)-1)), valinit=31, valstep=2)
        poly_slider = Slider(ax_poly, 'Poly', 0, 10, valinit=3, valstep=1)

        apply_ax = plt.axes([0.75, 0.02, 0.2, 0.06])
        apply_btn = Button(apply_ax, 'Apply')

        def update(_=None):
            try:
                w = int(win_slider.val)
                if w % 2 == 0:
                    w += 1
                p = int(poly_slider.val)
                p = min(p, w-1)

                for i in range(3):
                    if len(calib_eulers) >= w:
                        sm = savgol_filter(calib_eulers[:, i], w, p)
                    else:
                        sm = calib_eulers[:, i]
                    lines[i].set_ydata(sm)

                fig.canvas.draw_idle()
            except Exception as e:
                print(f"Euler SavGol update error: {e}")

        def apply_settings(event):
            w = int(win_slider.val); p = int(poly_slider.val)
            if w % 2 == 0: w += 1
            p = min(p, w-1)
            self.euler_savgol_params = {'window': w, 'poly': p}
            print("Saved Euler Savitzky-Golay params:", self.euler_savgol_params)
            apply_ax.set_facecolor('lightgreen')
            fig.canvas.draw()

        win_slider.on_changed(update)
        poly_slider.on_changed(update)
        apply_btn.on_clicked(apply_settings)

        update()
        plt.show()

        def apply_smoothing_to_sensor_data(data, alpha, method='ema', window_size=5):
            """
            Apply different smoothing methods to multi-axis sensor data
            
            Args:
                data: numpy array of shape (n_samples, 3) for X, Y, Z axes
                alpha: smoothing parameter (interpretation depends on method)
                method: smoothing method ('ema', 'kalman', 'savgol', 'gaussian', 'median')
                window_size: window size for applicable methods
                
            Returns:
                smoothed_data: numpy array of same shape as input
            """
            smoothed_data = np.zeros_like(data)
            
            # Apply smoothing to each axis independently
            for axis in range(3):  # X, Y, Z axes
                axis_data = data[:, axis]
                
                if method == 'ema':
                    # Exponential Moving Average
                    smoothed_data[0, axis] = axis_data[0]
                    for t in range(1, len(axis_data)):
                        smoothed_data[t, axis] = alpha * axis_data[t] + (1 - alpha) * smoothed_data[t-1, axis]
                        
                elif method == 'kalman':
                    # Simple 1D Kalman filter
                    Q = (1 - alpha) * 0.1  # Process noise
                    R = alpha * 0.1         # Measurement noise
                    
                    x = axis_data[0]  # Initial state
                    P = 1.0           # Initial error covariance
                    
                    smoothed_data[0, axis] = x
                    
                    for t in range(1, len(axis_data)):
                        # Predict
                        P = P + Q
                        
                        # Update
                        K = P / (P + R)  # Kalman gain
                        x = x + K * (axis_data[t] - x)
                        P = (1 - K) * P
                        
                        smoothed_data[t, axis] = x
                        
                elif method == 'savgol':
                    # Savitzky-Golay filter
                    try:
                        window_length = max(3, min(int(alpha * 50) + 1, len(axis_data) // 2))
                        if window_length % 2 == 0:
                            window_length += 1
                        # Ensure window length is valid
                        if window_length >= len(axis_data):
                            window_length = len(axis_data) - 1
                            if window_length % 2 == 0:
                                window_length -= 1
                        window_length = max(3, window_length)
                        poly_order = min(3, window_length - 1)
                        smoothed_data[:, axis] = savgol_filter(axis_data, window_length, poly_order)
                    except Exception as e:
                        print(f"Savgol filter error: {e}, using EMA fallback")
                        # Fallback to EMA
                        smoothed_data[0, axis] = axis_data[0]
                        for t in range(1, len(axis_data)):
                            smoothed_data[t, axis] = alpha * axis_data[t] + (1 - alpha) * smoothed_data[t-1, axis]
                    
                elif method == 'gaussian':
                    # Gaussian filter
                    sigma = alpha * 5  # Convert alpha to sigma
                    smoothed_data[:, axis] = ndimage.gaussian_filter1d(axis_data, sigma)
                    
                elif method == 'median':
                    # Median filter followed by EMA
                    try:
                        kernel_size = max(3, int(alpha * 20) + 1)
                        if kernel_size % 2 == 0:
                            kernel_size += 1
                        # Ensure kernel size is valid
                        kernel_size = min(kernel_size, len(axis_data))
                        if kernel_size % 2 == 0:
                            kernel_size -= 1
                        kernel_size = max(3, kernel_size)
                        
                        median_filtered = medfilt(axis_data, kernel_size)
                        
                        # Apply EMA to median filtered data
                        ema_alpha = 0.1
                        smoothed_data[0, axis] = median_filtered[0]
                        for t in range(1, len(median_filtered)):
                            smoothed_data[t, axis] = ema_alpha * median_filtered[t] + (1 - ema_alpha) * smoothed_data[t-1, axis]
                    except Exception as e:
                        print(f"Median filter error: {e}, using EMA fallback")
                        # Fallback to EMA
                        smoothed_data[0, axis] = axis_data[0]
                        for t in range(1, len(axis_data)):
                            smoothed_data[t, axis] = alpha * axis_data[t] + (1 - alpha) * smoothed_data[t-1, axis]
                
                else:
                    # Default to EMA if method not recognized
                    smoothed_data[0, axis] = axis_data[0]
                    for t in range(1, len(axis_data)):
                        smoothed_data[t, axis] = alpha * axis_data[t] + (1 - alpha) * smoothed_data[t-1, axis]
                        
            return smoothed_data
        
        # Create interactive plot
        print("Creating interactive plot...")
        
        fig, axes = plt.subplots(3, 3, figsize=(15, 10))
        
        # Initial smoothing parameters
        initial_acc_alpha = 0.1
        initial_gyro_alpha = 0.1
        initial_mag_alpha = 0.1
        initial_method = 'ema'
        
        # Apply initial smoothing
        acc_smoothed = apply_smoothing_to_sensor_data(acc_data, initial_acc_alpha, initial_method)
        gyro_smoothed = apply_smoothing_to_sensor_data(gyro_data, initial_gyro_alpha, initial_method)
        mag_smoothed = apply_smoothing_to_sensor_data(mag_data, initial_mag_alpha, initial_method)
        
        # Create plot lines for raw and smoothed data
        plot_lines_raw = []
        plot_lines_smooth = []
        
        # Sensor data organization: columns=sensors, rows=axes
        sensor_data = [acc_data, gyro_data, mag_data]
        sensor_smoothed = [acc_smoothed, gyro_smoothed, mag_smoothed]
        sensor_names = ['Accelerometer', 'Gyroscope', 'Magnetometer']
        sensor_units = ['Acceleration (g)', 'Angular Velocity (deg/s)', 'Magnetic Field (µT)']
        axis_names = ['X', 'Y', 'Z']
        colors = ['red', 'green', 'blue']
        
        for col in range(3):  # Sensor type (columns)
            for row in range(3):  # Axis (rows)
                ax = axes[row, col]
                
                # Plot raw data with much lower alpha (fainter)
                line_raw, = ax.plot(times, sensor_data[col][:, row], 
                                  color=colors[row], linewidth=1, alpha=0.15, 
                                  label=f'Raw {axis_names[row]}')
                
                # Plot smoothed data
                line_smooth, = ax.plot(times, sensor_smoothed[col][:, row], 
                                     color=colors[row], linewidth=2, 
                                     label=f'Smoothed {axis_names[row]}')
                
                plot_lines_raw.append(line_raw)
                plot_lines_smooth.append(line_smooth)
                
                ax.set_title(f'{sensor_names[col]} {axis_names[row]}')
                ax.set_xlabel('Time (s)')
                ax.set_ylabel(sensor_units[col])
                ax.grid(True, alpha=0.3)
                ax.legend()
        
        plt.tight_layout(pad=2.0)
        
        # Add controls - make room for sliders and controls
        plt.subplots_adjust(bottom=0.25, hspace=0.4, wspace=0.3)
        
        # Accelerometer controls
        ax_acc_slider = plt.axes([0.1, 0.15, 0.2, 0.03])
        acc_slider = Slider(ax_acc_slider, 'Acc Alpha', 0.01, 1.0, valinit=initial_acc_alpha, valstep=0.01)
        
        # Gyroscope controls  
        ax_gyro_slider = plt.axes([0.4, 0.15, 0.2, 0.03])
        gyro_slider = Slider(ax_gyro_slider, 'Gyro Alpha', 0.01, 1.0, valinit=initial_gyro_alpha, valstep=0.01)
        
        # Magnetometer controls
        ax_mag_slider = plt.axes([0.7, 0.15, 0.2, 0.03])
        mag_slider = Slider(ax_mag_slider, 'Mag Alpha', 0.01, 1.0, valinit=initial_mag_alpha, valstep=0.01)
        
        # Smoothing method selection
        ax_method_radio = plt.axes([0.1, 0.02, 0.6, 0.08])
        smoothing_methods = ['ema', 'kalman', 'savgol', 'gaussian', 'median']
        method_radio = RadioButtons(ax_method_radio, smoothing_methods, active=0)
        
        # Apply Settings button
        ax_apply_button = plt.axes([0.75, 0.05, 0.2, 0.04])
        apply_button = Button(ax_apply_button, 'Apply Settings')
        
        # Track current method
        current_method_state = {'method': 'ema'}
        
        def update_plots(val=None):
            """Update all plots with new smoothing parameters"""
            current_method = current_method_state['method']
            
            # Get current slider values
            acc_alpha = acc_slider.val
            gyro_alpha = gyro_slider.val
            mag_alpha = mag_slider.val
            
            try:
                # Apply smoothing with current parameters
                acc_smooth_new = apply_smoothing_to_sensor_data(acc_data, acc_alpha, current_method)
                gyro_smooth_new = apply_smoothing_to_sensor_data(gyro_data, gyro_alpha, current_method)
                mag_smooth_new = apply_smoothing_to_sensor_data(mag_data, mag_alpha, current_method)
                
                # Update plot data
                sensor_smooth_new = [acc_smooth_new, gyro_smooth_new, mag_smooth_new]
                
                line_idx = 0
                for col in range(3):  # Sensor type (columns)
                    for row in range(3):  # Axis (rows)
                        # Update smoothed line
                        plot_lines_smooth[line_idx].set_ydata(sensor_smooth_new[col][:, row])
                        line_idx += 1
                
                # Redraw
                fig.canvas.draw_idle()
            except Exception as e:
                print(f"Error updating plots: {e}")
        
        def method_changed(label):
            """Handle smoothing method change"""
            current_method_state['method'] = label
            update_plots()
        
        def apply_settings(event):
            """Save current smoothing settings to Hand instance variables"""
            # Get current values from sliders and method selection
            self.accelAlpha = acc_slider.val
            self.gyroAlpha = gyro_slider.val
            self.magAlpha = mag_slider.val
            self.rawSmoothingMethod = current_method_state['method']
            
            print(f"\n=== RAW SENSOR SMOOTHING SETTINGS APPLIED ===")
            print(f"Accelerometer Alpha: {self.accelAlpha:.3f}")
            print(f"Gyroscope Alpha: {self.gyroAlpha:.3f}")
            print(f"Magnetometer Alpha: {self.magAlpha:.3f}")
            print(f"Smoothing Method: {self.rawSmoothingMethod}")
            print("Settings saved to Hand instance variables.")
            
            # Update button color to indicate settings were applied
            ax_apply_button.set_facecolor('lightgreen')
            fig.canvas.draw()
            
            # Close the plot after a short delay to show the green button
            import threading
            def close_plot():
                import time
                time.sleep(0.5)  # Brief delay to show the green button
                plt.close(fig)

            threading.Thread(target=close_plot, daemon=True).start()
        
        # Connect callbacks
        acc_slider.on_changed(update_plots)
        gyro_slider.on_changed(update_plots)
        mag_slider.on_changed(update_plots)
        method_radio.on_clicked(method_changed)
        apply_button.on_clicked(apply_settings)
        
        # Add title
        fig.suptitle('Raw Sensor Data Tuning', fontsize=16, y=1)
        
        print("Interactive plot ready!")
        print("- Adjust Alpha sliders to change smoothing strength for each sensor type")
        print("- Select different smoothing methods using radio buttons")
        print("- Click 'Apply Settings' to save current parameters to Hand instance")
        print("- Red=X axis, Green=Y axis, Blue=Z axis")
        print("- Raw data is shown with thin transparent lines")
        print("- Smoothed data is shown with thick solid lines")
        
        plt.show()

    # * Read data from CSV and perform quaternion calibration for Hand
    def _calibrateFromCSV(self, filename):
        flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes = self._readCalibrationData(filename)
        # hand.calibrate(splaySamples, splayTimes, fistSamples, fistTimes, rollSamples, rollTimes, flexSamples, flexTimes, moveSamples, moveTimes)
        self._runCalibrations(flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes)
    
    # * Plot motion quaternion data from CSV and interactively tune beta and alpha
    def live_beta_tuning_analysis(self, csv_filename):
        samples, times, sample_rate, palm_accels, palm_gyros, palm_mags = self._readPalmMotionData(csv_filename)
        
        # Define beta values to test
        beta_values = np.arange(0.6, 0.91, 0.01)
        
        # Dictionary to store results for each beta
        beta_results = {}
        
        print("Processing data with different beta values...")
        
        for i, beta in enumerate(beta_values):
            print(f"\rProcessing beta {beta:.2f} ({i+1}/{len(beta_values)})", end='', flush=True)
            self.madgBeta = beta
            self._reset_filters()
            # Process all samples with this beta value
            self.betaTestQuaternions = []

            self._calibrateFromCSV(r"H:\Y4 S2\Skripsie\SkripsieCode\Python Files\RoboticHand\palm_calibration.csv")  # Ensure calibration is set before processing
            self._processSamples(samples, times)
            self.betaTestQuaternions = np.array(self.betaTestQuaternions)
            
            # Convert to Euler angles
            rotations = R.from_quat(self.betaTestQuaternions)
            euler_angles = rotations.as_euler('YZX', degrees=True)
            
            # Apply calibration if available
            if self.calibrated:
                calibrated_quats = []
                for q in self.betaTestQuaternions:
                    calib_rot = self.palmQuat_Calibrated_RotObj_inv * R.from_quat(q)
                    calibrated_quats.append(calib_rot.as_quat())
                
                calibrated_quats = np.array(calibrated_quats)
                calib_rotations = R.from_quat(calibrated_quats)
                calib_euler_angles = calib_rotations.as_euler('YZX', degrees=True)
                
                # Store the calibrated quaternions for plotting
                quaternions_for_storage = calibrated_quats
            else:
                calib_euler_angles = euler_angles.copy()
                quaternions_for_storage = self.betaTestQuaternions
            
            # Store both smoothed and unsmoothed versions
            calib_euler_angles_unsmoothed = calib_euler_angles.copy()
            self._smoothEulerAngles(calib_euler_angles)

            # Store results with calibrated quaternions
            beta_results[beta] = {
                'quaternions': quaternions_for_storage,  # These are now calibrated frame quaternions
                'euler_angles': euler_angles,
                'calib_euler_angles': calib_euler_angles,
                'calib_euler_angles_unsmoothed': calib_euler_angles_unsmoothed  # For real-time smoothing
            }
        
        print(f"\nCompleted processing {len(beta_values)} beta values")
        
        # Calculate accelerometer-based orientation for comparison
        accel_eulers = np.zeros((len(times), 3))
        
        for i in range(len(times)):
            ax, ay, az = palm_accels[i]
            
            # Calculate roll and pitch from accelerometer
            roll = np.arctan2(ay, az) * 180 / np.pi
            pitch = np.arctan2(-ax, np.sqrt(ay**2 + az**2)) * 180 / np.pi
            yaw = 0  # Cannot determine yaw from accelerometer alone
            
            accel_eulers[i] = [pitch, yaw, roll]  # Swapped: pitch goes to yaw plot, yaw goes to pitch plot
        
        # Create interactive plot
        print("Creating interactive plot...")
        
        fig, axes = plt.subplots(1, 3, figsize=(15, 5))
        
        # Initial beta value
        initial_beta = 0.35
        initial_idx = np.argmin(np.abs(beta_values - initial_beta))
        
        # Plot setup
        euler_labels = ['Yaw (Z)', 'Pitch (Y)', 'Roll (X)']
        colors = ['red', 'green', 'blue']
        
        # Create plot lines (will be updated by slider)
        plot_lines = []
        accel_lines = []
        
        # Define what accelerometer data corresponds to each quaternion angle
        accel_labels = ['Accelerometer Pitch', 'Accelerometer Yaw (Zero)', 'Accelerometer Roll']
        
        for i in range(3):
            # Comparison with accelerometer plots only
            line, = axes[i].plot(times, beta_results[beta_values[initial_idx]]['calib_euler_angles'][:, i], 
                                  color=colors[i], linewidth=2, alpha=0.8, label=f'Quaternion {euler_labels[i]}')
            accel_line, = axes[i].plot(times, accel_eulers[:, i], color=colors[i], 
                                        linestyle='--', linewidth=1, alpha=0.6, label=accel_labels[i])
            
            axes[i].set_title(f'Quaternion {euler_labels[i]} vs {accel_labels[i]} (Beta={initial_beta:.2f})')
            axes[i].set_xlabel('Time (s)')
            axes[i].set_ylabel('Angle (degrees)')
            axes[i].set_ylim(-200, 200)  # Fixed y-axis limits
            axes[i].grid(True, alpha=0.3)
            axes[i].legend()
            plot_lines.append(line)
            accel_lines.append(accel_line)
        
        plt.tight_layout(pad=2.0)
        
        # Add controls - make room for sliders and dropdown
        plt.subplots_adjust(bottom=0.25, hspace=0.4, wspace=0.3)
        ax_beta_slider = plt.axes([0.1, 0.15, 0.35, 0.03])
        ax_alpha_slider = plt.axes([0.55, 0.15, 0.35, 0.03])
        ax_method_dropdown = plt.axes([0.1, 0.02, 0.6, 0.08])
        
        # Beta slider
        beta_slider = Slider(ax_beta_slider, 'Beta', 0.01, 0.91, valinit=initial_beta, valstep=0.01)
        
        # Alpha slider for smoothing
        initial_alpha = 0.1
        alpha_slider = Slider(ax_alpha_slider, 'Alpha (Smoothing)', 0.01, 1.0, valinit=initial_alpha, valstep=0.01)
        
        # Smoothing method dropdown
        from matplotlib.widgets import RadioButtons
        smoothing_methods = ['ema', 'kalman', 'savgol', 'gaussian', 'median']
        method_radio = RadioButtons(ax_method_dropdown, smoothing_methods, active=0)
        
        def apply_custom_smoothing(euler_data, alpha, method='ema'):
            """
            Apply different smoothing methods to Euler angle data
            
            Methods:
            - 'ema': Exponential Moving Average (original)
            - 'kalman': Simple 1D Kalman filter
            - 'savgol': Savitzky-Golay filter
            - 'gaussian': Gaussian filter
            - 'median': Median filter with EMA
            """
            smoothed_data = np.zeros_like(euler_data)
            
            if method == 'ema':
                # Original EMA method
                smoothed_data[0] = euler_data[0]
                for t in range(1, len(euler_data)):
                    smoothed_data[t] = alpha * euler_data[t] + (1 - alpha) * smoothed_data[t-1]
                    
            elif method == 'kalman':
                # Simple 1D Kalman filter
                # Process noise (how much we trust the model)
                Q = (1 - alpha) * 0.1  # Lower alpha = trust model more
                # Measurement noise (how much we trust measurements) 
                R = alpha * 0.1        # Higher alpha = trust measurements more
                
                # Initialize
                x_est = euler_data[0]  # Initial state estimate
                P_est = 1.0           # Initial error covariance
                
                smoothed_data[0] = x_est
                
                for t in range(1, len(euler_data)):
                    # Predict step
                    x_pred = x_est  # Assume constant velocity model
                    P_pred = P_est + Q
                    
                    # Update step
                    K = P_pred / (P_pred + R)  # Kalman gain
                    x_est = x_pred + K * (euler_data[t] - x_pred)
                    P_est = (1 - K) * P_pred
                    
                    smoothed_data[t] = x_est
                    
            elif method == 'savgol':
                # Savitzky-Golay filter (preserves features better)
                from scipy.signal import savgol_filter
                window_length = max(5, int(len(euler_data) * alpha * 0.1))
                if window_length % 2 == 0:
                    window_length += 1  # Must be odd
                window_length = min(window_length, len(euler_data))
                if window_length >= 3:
                    smoothed_data = savgol_filter(euler_data, window_length, polyorder=2)
                else:
                    smoothed_data = euler_data.copy()
                    
            elif method == 'gaussian':
                # Gaussian filter
                from scipy.ndimage import gaussian_filter1d
                sigma = (1 - alpha) * 3  # Higher alpha = less smoothing
                smoothed_data = gaussian_filter1d(euler_data, sigma=sigma)
                
            elif method == 'median':
                # Median filter followed by EMA (good for removing spikes)
                from scipy.signal import medfilt
                kernel_size = max(3, int((1 - alpha) * 9))
                if kernel_size % 2 == 0:
                    kernel_size += 1
                median_filtered = medfilt(euler_data, kernel_size=kernel_size)
                
                # Apply EMA to median filtered data
                smoothed_data[0] = median_filtered[0]
                for t in range(1, len(median_filtered)):
                    smoothed_data[t] = alpha * median_filtered[t] + (1 - alpha) * smoothed_data[t-1]
            
            return smoothed_data
        
        def update_plot(val=None):
            beta = beta_slider.val
            alpha = alpha_slider.val
            method = method_radio.value_selected
            beta_idx = np.argmin(np.abs(beta_values - beta))
            selected_beta = beta_values[beta_idx]
            
            # Get unsmoothed data and apply custom smoothing
            unsmoothed_data = beta_results[selected_beta]['calib_euler_angles_unsmoothed']
            
            # Apply smoothing with current alpha value and method
            smoothed_data = np.zeros_like(unsmoothed_data)
            try:
                for i in range(3):
                    smoothed_data[:, i] = apply_custom_smoothing(unsmoothed_data[:, i], alpha, method)
            except Exception as e:
                print(f"Smoothing error with method {method}: {e}")
                # Fallback to EMA if other method fails
                for i in range(3):
                    smoothed_data[:, i] = apply_custom_smoothing(unsmoothed_data[:, i], alpha, 'ema')
                method = 'ema (fallback)'
            
            # Update quaternion plots
            for i in range(3):
                plot_lines[i].set_ydata(smoothed_data[:, i])
                axes[i].set_title(f'Quaternion {euler_labels[i]} vs {accel_labels[i]}\n(Beta={selected_beta:.2f}, Alpha={alpha:.2f}, Method={method})')
                
                # Keep fixed y-limits from -200 to 200 degrees
                axes[i].set_ylim(-200, 200)
            
            fig.canvas.draw()
        
        beta_slider.on_changed(update_plot)
        alpha_slider.on_changed(update_plot)
        method_radio.on_clicked(update_plot)
        
        # Add title at the top
        plt.suptitle('Interactive Beta Tuning on Motion Data', 
                     fontsize=16, y=0.98)
        
        plt.show()

    # * Plot motion quaternion data from CSV using current beta, alpha, and smoothing settings
    def set_beta_data_analysis(self, csv_filename):
        """
        Fixed-parameter data analysis tool using pre-configured beta, alpha, and smoothing settings.
        Processes recorded sensor data using the current class settings (madgBeta, smoothAlpha, smoothingFunction)
        and plots the results alongside accelerometer data for comparison.
        
        Args:
            csv_filename: Path to CSV file containing sensor data recorded with record mode
        """
        import csv
        import matplotlib.pyplot as plt
        from scipy.spatial.transform import Rotation as R
        
        print(f"Starting set beta data analysis for {csv_filename}")
        print(f"Using settings: Beta={self.madgBeta:.3f}, Alpha={self.quatAlpha:.3f}, Method='{self.quatSmoothingMethod}'")
        
        # Read sensor data from CSV
        times = []
        samples = []
        palm_accels = []
        palm_gyros = []
        palm_mags = []
        
        with open(csv_filename, 'r') as csvfile:
            reader = csv.reader(csvfile)
            header = next(reader)  # Skip header
            
            for row in reader:
                times.append(float(row[0]))
                samples.append([float(row[1]), float(row[2]), float(row[3]), 
                                float(row[4]), float(row[5]), float(row[6]), 
                                float(row[7]), float(row[8]), float(row[9])])
                palm_accels.append([float(row[1]), float(row[2]), float(row[3])])
                palm_gyros.append([float(row[4]), float(row[5]), float(row[6])])
                palm_mags.append([float(row[7]), float(row[8]), float(row[9])])

        times = np.array(times)
        samples = np.array(samples)
        palm_accels = np.array(palm_accels)
        palm_gyros = np.array(palm_gyros)
        palm_mags = np.array(palm_mags)

        print(f"Loaded {len(times)} samples over {times[-1]:.2f} seconds")
        
        # Calculate sample rate
        dt_samples = np.diff(times)
        avg_dt = np.mean(dt_samples)
        sample_rate = 1.0 / avg_dt
        print(f"Average sample rate: {sample_rate:.1f} Hz")
        
        # Use current class beta setting
        current_beta = self.madgBeta
        print(f"Processing data with beta={current_beta:.3f}")
        
        # Reset filters and process with current beta
        self._reset_filters()
        self.betaTestQuaternions = []

        # Ensure calibration is loaded before processing
        if hasattr(self, 'palmQuat_Calibrated_RotObj_inv') and self.calibrated:
            print("Using existing calibration data")
        else:
            print("Loading calibration from CSV...")
            self._calibrateFromCSV("palm_calibration.csv")
        
        # Process all samples with current beta value and smoothing settings
        self._processSamples(samples, times)
        self.betaTestQuaternions = np.array(self.betaTestQuaternions)
        
        # Convert to Euler angles
        rotations = R.from_quat(self.betaTestQuaternions)
        euler_angles = rotations.as_euler('YZX', degrees=True)
        
        # Apply calibration if available
        if self.calibrated:
            calibrated_quats = []
            for q in self.betaTestQuaternions:
                calib_rot = self.palmQuat_Calibrated_RotObj_inv * R.from_quat(q)
                calibrated_quats.append(calib_rot.as_quat())
            
            calibrated_quats = np.array(calibrated_quats)
            calib_rotations = R.from_quat(calibrated_quats)
            calib_euler_angles = calib_rotations.as_euler('YZX', degrees=True)
        else:
            print("Warning: No calibration available, using world frame angles")
            calib_euler_angles = euler_angles.copy()
        
        # Apply live smoothing using current class settings
        print(f"Applying {self.quatSmoothingMethod} smoothing with alpha={self.quatAlpha:.3f}")
        
        # Reset live smoothing state for clean processing
        self._resetLiveSmoothing()
        
        # Apply smoothing to each data point sequentially to simulate live processing
        smoothed_euler_angles = np.zeros_like(calib_euler_angles)
        
        for i in range(len(calib_euler_angles)):
            # Apply live smoothing to each data point
            smoothed_point = self._applyLiveSmoothing(calib_euler_angles[i])
            smoothed_euler_angles[i] = smoothed_point
        
        print(f"Completed processing with live smoothing")
        
        # Calculate accelerometer-based orientation for comparison
        accel_eulers = np.zeros((len(times), 3))
        
        for i in range(len(times)):
            ax, ay, az = palm_accels[i]
            
            # Calculate roll and pitch from accelerometer
            roll = np.arctan2(ay, az) * 180 / np.pi
            pitch = np.arctan2(-ax, np.sqrt(ay**2 + az**2)) * 180 / np.pi
            yaw = 0  # Cannot determine yaw from accelerometer alone
            
            accel_eulers[i] = [pitch, yaw, roll]  # Swapped: pitch goes to yaw plot, yaw goes to pitch plot
        
        # Create static plot (same layout as interactive version)
        print("Creating analysis plot...")
        
        fig, axes = plt.subplots(1, 3, figsize=(15, 5))
        
        # Plot setup
        euler_labels = ['Yaw (Z)', 'Pitch (Y)', 'Roll (X)']
        colors = ['red', 'green', 'blue']
        
        # Define what accelerometer data corresponds to each quaternion angle
        accel_labels = ['Accelerometer Pitch', 'Accelerometer Yaw (Zero)', 'Accelerometer Roll']
        
        for i in range(3):
            # Plot quaternion data with current settings
            axes[i].plot(times, smoothed_euler_angles[:, i], 
                          color=colors[i], linewidth=2, alpha=0.8, label=f'Quaternion {euler_labels[i]}')
            
            # Plot accelerometer comparison data
            axes[i].plot(times, accel_eulers[:, i], color=colors[i], 
                          linestyle='--', linewidth=1, alpha=0.6, label=accel_labels[i])
            
            axes[i].set_title(f'{euler_labels[i]} vs {accel_labels[i]}\n(β={current_beta:.3f}, α={self.quatAlpha:.3f}, {self.quatSmoothingMethod})')
            axes[i].set_xlabel('Time (s)')
            axes[i].set_ylabel('Angle (degrees)')
            axes[i].grid(True, alpha=0.3)
            axes[i].legend()
            
            # Add statistics
            quat_data = smoothed_euler_angles[:, i]
            accel_data = accel_eulers[:, i]
            
            quat_mean = np.mean(quat_data)
            quat_std = np.std(quat_data)
            quat_range = np.max(quat_data) - np.min(quat_data)
            
            # Calculate difference between methods
            diff = quat_data - accel_data
            mean_diff = np.mean(diff)
            std_diff = np.std(diff)
            
            stats_text = f'Quat: μ={quat_mean:.1f}°, σ={quat_std:.1f}°\nΔ: μ={mean_diff:.1f}°, σ={std_diff:.1f}°'
            axes[i].text(0.02, 0.98, stats_text, transform=axes[i].transAxes, 
                        verticalalignment='top', bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8),
                        fontsize=9)
        
        plt.tight_layout()
        plt.suptitle(f'Motion Data Analysis - {self.quatSmoothingMethod.upper()}', 
                     fontsize=16, y=0.1)
        plt.subplots_adjust(top=0.90)
        
        # Save plot
        plot_filename = csv_filename.replace('.csv', f'_set_beta_analysis_{self.quatSmoothingMethod}.png')
        plt.savefig(plot_filename, dpi=300, bbox_inches='tight')
        print(f"Analysis plot saved as: {plot_filename}")
        
        plt.show()
        
        # Print summary
        print(f"\n=== SET BETA ANALYSIS SUMMARY ===")
        print(f"File: {csv_filename}")
        print(f"Duration: {times[-1]:.2f} seconds")
        print(f"Samples: {len(times)}")
        print(f"Sample rate: {sample_rate:.1f} Hz")
        print(f"Beta: {current_beta:.3f}")
        print(f"Alpha: {self.quatAlpha:.3f}")  
        print(f"Smoothing: {self.quatSmoothingMethod}")
        
        print(f"\n=== EULER ANGLE STATISTICS ===")
        for i, label in enumerate(euler_labels):
            quat_mean = np.mean(smoothed_euler_angles[:, i])
            quat_std = np.std(smoothed_euler_angles[:, i])
            quat_range = np.max(smoothed_euler_angles[:, i]) - np.min(smoothed_euler_angles[:, i])
            print(f"{label}: Mean={quat_mean:.1f}°, Std={quat_std:.1f}°, Range={quat_range:.1f}°")
        
        return {
            'times': times,
            'euler_angles': smoothed_euler_angles,
            'accel_angles': accel_eulers,
            'settings': {
                'beta': current_beta,
                'alpha': self.quatAlpha,
                'method': self.quatSmoothingMethod
            },
            'plot_filename': plot_filename
        }

    # * Plot calibration quaternion data from CSV and interactively tune beta and alpha
    def calibrationBetaTuningCSV(self, filename, snip=500):
        """
        Interactive beta tuning analysis tool for calibration data.
        Cycles through beta values from 0.01 to 0.91 in steps of 0.01,
        processes calibration sensor data with each beta value,
        and provides interactive plotting to compare stability across positions.
        
        Args:
            flatSamples, flatTimes: Flat position calibration data
            rightSamples, rightTimes: Right tilt calibration data  
            leftSamples, leftTimes: Left tilt calibration data
            upsideDownSamples, upsideDownTimes: Upside down calibration data
        """
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Slider, RadioButtons, Button
        from scipy.spatial.transform import Rotation as R
        import numpy as np
        import csv
        
        print("Starting calibration beta tuning analysis...")
        # Read calibration data from CSV
        flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes = self._readCalibrationData(filename)    
        
        # > Smooth the calibration data based on set parameters
        self._smoothCalibrationData(flatSamples[:snip], rightSamples[:snip], leftSamples[:snip], upsideDownSamples[:snip])
        
        # > Test beta values on smoothed data to see quaternion stability
        # Define beta values to test
        beta_values = np.arange(0.6, 0.91, 0.01)
        
        # Dictionary to store results for each beta
        beta_results = {}
        
        print("Processing calibration data with different beta values...")
        
        for i, beta in enumerate(beta_values):
            print(f"\rProcessing beta {beta:.2f} ({i+1}/{len(beta_values)})", end='', flush=True)
            self.madgBeta = beta
            
            # Process each position separately with filter resets between them
            
            # === FLAT POSITION ===
            self._reset_filters()
            self._processSamples(flatSamples, flatTimes)
            flat_quaternions = np.array(self.betaTestQuaternions)

            # === RIGHT POSITION ===
            self._reset_filters()
            self._processSamples(rightSamples, rightTimes)
            right_quaternions = np.array(self.betaTestQuaternions)

            # === LEFT POSITION ===
            self._reset_filters()
            self._processSamples(leftSamples, leftTimes)
            left_quaternions = np.array(self.betaTestQuaternions)

            # === UPSIDE DOWN POSITION ===
            self._reset_filters()
            self._processSamples(upsideDownSamples, upsideDownTimes)
            upside_quaternions = np.array(self.betaTestQuaternions)
            
            # Combine all quaternions with position tracking
            quaternions = np.vstack([flat_quaternions, right_quaternions, left_quaternions, upside_quaternions])
            
            # Create position labels and times arrays
            position_labels = (['flat'] * len(flat_quaternions) + 
                             ['right'] * len(right_quaternions) + 
                             ['left'] * len(left_quaternions) + 
                             ['upside_down'] * len(upside_quaternions))
            
            all_times = np.concatenate([flatTimes, rightTimes, leftTimes, upsideDownTimes])
            
            # Convert to Euler angles
            rotations = R.from_quat(quaternions)
            euler_angles = rotations.as_euler('YZX', degrees=True)
            
            # Store both smoothed and unsmoothed versions
            euler_angles_unsmoothed = euler_angles.copy()
            self._smoothEulerAngles(euler_angles)

            # Store results
            beta_results[beta] = {
                'quaternions': quaternions,
                'euler_angles': euler_angles,
                'euler_angles_unsmoothed': euler_angles_unsmoothed,
                'position_labels': position_labels,
                'times': all_times
            }
        
        print(f"\nCompleted processing {len(beta_values)} beta values")
        
        # Create interactive plot
        print("Creating interactive calibration analysis plot...")
        
        fig, axes = plt.subplots(2, 2, figsize=(8, 5))
        axes = axes.flatten()
        
        # Initial beta value
        initial_beta = 0.35
        initial_idx = np.argmin(np.abs(beta_values - initial_beta))
        
        # Plot setup
        euler_labels = ['Yaw (Z)', 'Pitch (Y)', 'Roll (X)']
        colors = ['red', 'green', 'blue']
        position_colors = {'flat': 'blue', 'right': 'red', 'left': 'green', 'upside_down': 'orange'}
        
        # Create plot lines for each position and angle
        plot_data = {}
        
        # Calculate position indices for splitting data (using the last beta's position_labels)
        final_position_labels = beta_results[beta_values[-1]]['position_labels']
        flat_indices = [i for i, label in enumerate(final_position_labels) if label == 'flat']
        right_indices = [i for i, label in enumerate(final_position_labels) if label == 'right']
        left_indices = [i for i, label in enumerate(final_position_labels) if label == 'left']
        upside_indices = [i for i, label in enumerate(final_position_labels) if label == 'upside_down']
        
        position_indices = {
            'flat': flat_indices,
            'right': right_indices, 
            'left': left_indices,
            'upside_down': upside_indices
        }
        
        # Plot 1: Euler angles over time for all positions
        for pos_name, indices in position_indices.items():
            if len(indices) > 0:
                pos_times = beta_results[beta_values[initial_idx]]['times'][indices]
                pos_eulers = beta_results[beta_values[initial_idx]]['euler_angles'][indices]
                
                for i in range(3):
                    axes[i].plot(pos_times, pos_eulers[:, i], 
                               color=position_colors[pos_name], linewidth=2, 
                               label=f'{pos_name.title()} {euler_labels[i]}', alpha=0.8)
                    axes[i].set_title(f'Calibration Positions - {euler_labels[i]} (Beta={initial_beta:.2f})')
                    axes[i].set_xlabel('Time (s)')
                    axes[i].set_ylabel('Angle (degrees)')
                    axes[i].grid(True, alpha=0.3)
                    axes[i].legend()
        
        # Plot 4: Standard deviation across positions for current beta
        position_names = list(position_indices.keys())
        std_data = []
        
        for pos_name, indices in position_indices.items():
            if len(indices) > 0:
                pos_eulers = beta_results[beta_values[initial_idx]]['euler_angles'][indices]
                pos_std = np.std(pos_eulers, axis=0)  # Std for each Euler angle
                std_data.append(pos_std)
        
        std_data = np.array(std_data)
        
        x_pos = np.arange(len(position_names))
        width = 0.25
        
        for i in range(3):
            axes[3].bar(x_pos + i*width, std_data[:, i], width, 
                       label=f'{euler_labels[i]} Std Dev', color=colors[i], alpha=0.7)
        
        axes[3].set_title(f'Position Stability Comparison (Beta={initial_beta:.2f})')
        axes[3].set_xlabel('Calibration Position')
        axes[3].set_ylabel('Standard Deviation (degrees)')
        axes[3].set_xticks(x_pos + width)
        axes[3].set_xticklabels([name.title() for name in position_names], rotation=0)
        axes[3].legend()
        axes[3].grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        # Add controls - make more room for button
        plt.subplots_adjust(bottom=0.3)
        ax_beta_slider = plt.axes([0.1, 0.17, 0.8, 0.03])
        ax_alpha_slider = plt.axes([0.1, 0.12, 0.8, 0.03])
        ax_method_dropdown = plt.axes([0.1, 0.02, 0.6, 0.08])
        ax_apply_button = plt.axes([0.75, 0.05, 0.2, 0.04])

        
        # Beta slider
        beta_slider = Slider(ax_beta_slider, 'Beta', 0.01, 0.91, valinit=initial_beta, valstep=0.01)
        
        # Alpha slider for smoothing
        initial_alpha = 0.1
        alpha_slider = Slider(ax_alpha_slider, 'Alpha (Smoothing)', 0.01, 1.0, valinit=initial_alpha, valstep=0.01)
        
        # Smoothing method dropdown
        smoothing_methods = ['ema', 'kalman', 'savgol', 'gaussian', 'median']
        method_radio = RadioButtons(ax_method_dropdown, smoothing_methods, active=0)
        
        # Apply settings button
        apply_button = Button(ax_apply_button, 'Apply Settings')
        
        def apply_settings(event):
            """Apply current slider values and method selection to class variables"""
            self.madgBeta = beta_slider.val
            self.quatAlpha = alpha_slider.val  
            self.quatSmoothingMethod = method_radio.value_selected
            
            print(f"\n=== SETTINGS APPLIED ===")
            print(f"Beta: {self.madgBeta:.3f}")
            print(f"Alpha: {self.quatAlpha:.3f}")
            print(f"Smoothing Method: {self.quatSmoothingMethod}")
            print("Settings have been saved to Hand class variables")
            
            # Update button color to indicate settings were applied
            ax_apply_button.set_facecolor('lightgreen')
            fig.canvas.draw()
            
            # Close the plot after a short delay to show the green button
            import threading
            def close_plot():
                import time
                time.sleep(0.5)  # Brief delay to show the green button
                plt.close(fig)

            threading.Thread(target=close_plot, daemon=True).start()
            self._runCalibrations(flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes)
        
        apply_button.on_clicked(apply_settings)

        def apply_custom_smoothing(euler_data, alpha, method='ema'):
            """Apply different smoothing methods to Euler angle data"""
            smoothed_data = np.zeros_like(euler_data)
            
            if method == 'ema':
                smoothed_data[0] = euler_data[0]
                for t in range(1, len(euler_data)):
                    smoothed_data[t] = alpha * euler_data[t] + (1 - alpha) * smoothed_data[t-1]
                    
            elif method == 'kalman':
                Q = (1 - alpha) * 0.1
                R = alpha * 0.1
                x_est = euler_data[0]
                P_est = 1.0
                smoothed_data[0] = x_est
                
                for t in range(1, len(euler_data)):
                    x_pred = x_est
                    P_pred = P_est + Q
                    K = P_pred / (P_pred + R)
                    x_est = x_pred + K * (euler_data[t] - x_pred)
                    P_est = (1 - K) * P_pred
                    smoothed_data[t] = x_est
                    
            elif method == 'savgol':
                from scipy.signal import savgol_filter
                window_length = max(5, int(len(euler_data) * alpha * 0.1))
                if window_length % 2 == 0:
                    window_length += 1
                window_length = min(window_length, len(euler_data))
                if window_length >= 3:
                    smoothed_data = savgol_filter(euler_data, window_length, polyorder=2)
                else:
                    smoothed_data = euler_data.copy()
                    
            elif method == 'gaussian':
                from scipy.ndimage import gaussian_filter1d
                sigma = (1 - alpha) * 3
                smoothed_data = gaussian_filter1d(euler_data, sigma=sigma)
                
            elif method == 'median':
                from scipy.signal import medfilt
                kernel_size = max(3, int((1 - alpha) * 9))
                if kernel_size % 2 == 0:
                    kernel_size += 1
                median_filtered = medfilt(euler_data, kernel_size=kernel_size)
                
                smoothed_data[0] = median_filtered[0]
                for t in range(1, len(median_filtered)):
                    smoothed_data[t] = alpha * median_filtered[t] + (1 - alpha) * smoothed_data[t-1]
            
            return smoothed_data
        
        def update_plot(val=None):
            beta = beta_slider.val
            alpha = alpha_slider.val
            method = method_radio.value_selected
            beta_idx = np.argmin(np.abs(beta_values - beta))
            selected_beta = beta_values[beta_idx]
            
            # Clear all plots
            for ax in axes:
                ax.clear()
            
            # Get unsmoothed data and apply custom smoothing
            unsmoothed_data = beta_results[selected_beta]['euler_angles_unsmoothed']
            
            # Apply smoothing
            smoothed_data = np.zeros_like(unsmoothed_data)
            try:
                for i in range(3):
                    smoothed_data[:, i] = apply_custom_smoothing(unsmoothed_data[:, i], alpha, method)
            except Exception as e:
                print(f"Smoothing error with method {method}: {e}")
                for i in range(3):
                    smoothed_data[:, i] = apply_custom_smoothing(unsmoothed_data[:, i], alpha, 'ema')
                method = 'ema (fallback)'
            
            # Replot Euler angles for each position
            for pos_name, indices in position_indices.items():
                if len(indices) > 0:
                    pos_times = beta_results[selected_beta]['times'][indices]
                    pos_eulers = smoothed_data[indices]
                    
                    for i in range(3):
                        axes[i].plot(pos_times, pos_eulers[:, i], 
                                   color=position_colors[pos_name], linewidth=2, 
                                   label=f'{pos_name.title()}', alpha=0.8)
                        axes[i].set_title(f'{euler_labels[i]} (Beta={selected_beta:.2f}, Alpha={alpha:.2f}, {method})')
                        axes[i].set_xlabel('Time (s)')
                        axes[i].set_ylabel('Angle (degrees)')
                        axes[i].grid(True, alpha=0.3)
                        axes[i].legend()
            
            # Update stability comparison
            std_data = []
            for pos_name, indices in position_indices.items():
                if len(indices) > 0:
                    pos_eulers = smoothed_data[indices]
                    pos_std = np.std(pos_eulers, axis=0)
                    std_data.append(pos_std)
            
            std_data = np.array(std_data)
            x_pos = np.arange(len(position_names))
            width = 0.25
            
            for i in range(3):
                axes[3].bar(x_pos + i*width, std_data[:, i], width, 
                           label=f'{euler_labels[i]}', color=colors[i], alpha=0.7)
            
            axes[3].set_title(f'Stability Comparison (Beta={selected_beta:.2f}, {method})')
            axes[3].set_xlabel('Calibration Position')
            axes[3].set_ylabel('Standard Deviation (degrees)')
            axes[3].set_xticks(x_pos + width)
            axes[3].set_xticklabels([name.title() for name in position_names], rotation=0)
            axes[3].legend()
            axes[3].grid(True, alpha=0.3)
            
            fig.canvas.draw()
        
        beta_slider.on_changed(update_plot)
        alpha_slider.on_changed(update_plot)
        method_radio.on_clicked(update_plot)
        
        # Add title at the top
        plt.suptitle('Interactive Beta Tuning for Calibration Data', 
                     fontsize=16, y=0.98)
        
        plt.show()

    def calibrationBetaTuningLive(self, flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes):
        """
        Interactive beta tuning analysis tool for calibration data.
        Cycles through beta values from 0.01 to 0.91 in steps of 0.01,
        processes calibration sensor data with each beta value,
        and provides interactive plotting to compare stability across positions.
        
        Args:
            flatSamples, flatTimes: Flat position calibration data
            rightSamples, rightTimes: Right tilt calibration data  
            leftSamples, leftTimes: Left tilt calibration data
            upsideDownSamples, upsideDownTimes: Upside down calibration data
        """
        
        print("Starting calibration beta tuning analysis...")
        # Read calibration data from CSV
        # > Smooth the calibration data based on set parameters
        self._smoothCalibrationData(flatSamples, rightSamples, leftSamples, upsideDownSamples)
        
        # > Test beta values on smoothed data to see quaternion stability
        # Define beta values to test
        beta_values = np.arange(0.01, 0.91, 0.01)
        
        # Dictionary to store results for each beta
        beta_results = {}
        
        print("Processing calibration data with different beta values...")
        
        for i, beta in enumerate(beta_values):
            print(f"\rProcessing beta {beta:.2f} ({i+1}/{len(beta_values)})", end='', flush=True)
            self.madgBeta = beta
            
            # Process each position separately with filter resets between them
            
            # === FLAT POSITION ===
            self._reset_filters()
            self._processSamples(flatSamples, flatTimes)
            flat_quaternions = np.array(self.betaTestQuaternions)

            # === RIGHT POSITION ===
            self._reset_filters()
            self._processSamples(rightSamples, rightTimes)
            right_quaternions = np.array(self.betaTestQuaternions)

            # === LEFT POSITION ===
            self._reset_filters()
            self._processSamples(leftSamples, leftTimes)
            left_quaternions = np.array(self.betaTestQuaternions)

            # === UPSIDE DOWN POSITION ===
            self._reset_filters()
            self._processSamples(upsideDownSamples, upsideDownTimes)
            upside_quaternions = np.array(self.betaTestQuaternions)
            
            # Combine all quaternions with position tracking
            quaternions = np.vstack([flat_quaternions, right_quaternions, left_quaternions, upside_quaternions])
            
            # Create position labels and times arrays
            position_labels = (['flat'] * len(flat_quaternions) + 
                             ['right'] * len(right_quaternions) + 
                             ['left'] * len(left_quaternions) + 
                             ['upside_down'] * len(upside_quaternions))
            
            all_times = np.concatenate([flatTimes, rightTimes, leftTimes, upsideDownTimes])
            
            # Convert to Euler angles
            rotations = R.from_quat(quaternions)
            euler_angles = rotations.as_euler('YZX', degrees=True)
            
            # Store both smoothed and unsmoothed versions
            euler_angles_unsmoothed = euler_angles.copy()
            self._smoothEulerAngles(euler_angles)

            # Store results
            beta_results[beta] = {
                'quaternions': quaternions,
                'euler_angles': euler_angles,
                'euler_angles_unsmoothed': euler_angles_unsmoothed,
                'position_labels': position_labels,
                'times': all_times
            }
        
        print(f"\nCompleted processing {len(beta_values)} beta values")
        
        # Create interactive plot
        print("Creating interactive calibration analysis plot...")
        
        fig, axes = plt.subplots(2, 2, figsize=(16, 10))
        axes = axes.flatten()
        
        # Initial beta value
        initial_beta = 0.35
        initial_idx = np.argmin(np.abs(beta_values - initial_beta))
        
        # Plot setup
        euler_labels = ['Yaw (Z)', 'Pitch (Y)', 'Roll (X)']
        colors = ['red', 'green', 'blue']
        position_colors = {'flat': 'blue', 'right': 'red', 'left': 'green', 'upside_down': 'orange'}
        
        # Create plot lines for each position and angle
        plot_data = {}
        
        # Calculate position indices for splitting data (using the last beta's position_labels)
        final_position_labels = beta_results[beta_values[-1]]['position_labels']
        flat_indices = [i for i, label in enumerate(final_position_labels) if label == 'flat']
        right_indices = [i for i, label in enumerate(final_position_labels) if label == 'right']
        left_indices = [i for i, label in enumerate(final_position_labels) if label == 'left']
        upside_indices = [i for i, label in enumerate(final_position_labels) if label == 'upside_down']
        
        position_indices = {
            'flat': flat_indices,
            'right': right_indices, 
            'left': left_indices,
            'upside_down': upside_indices
        }
        
        # Plot 1: Euler angles over time for all positions
        for pos_name, indices in position_indices.items():
            if len(indices) > 0:
                pos_times = beta_results[beta_values[initial_idx]]['times'][indices]
                pos_eulers = beta_results[beta_values[initial_idx]]['euler_angles'][indices]
                
                for i in range(3):
                    axes[i].plot(pos_times, pos_eulers[:, i], 
                               color=position_colors[pos_name], linewidth=2, 
                               label=f'{pos_name.title()} {euler_labels[i]}', alpha=0.8)
                    axes[i].set_title(f'Calibration Positions - {euler_labels[i]} (Beta={initial_beta:.2f})')
                    axes[i].set_xlabel('Time (s)')
                    axes[i].set_ylabel('Angle (degrees)')
                    axes[i].grid(True, alpha=0.3)
                    axes[i].legend()
        
        # Plot 4: Standard deviation across positions for current beta
        position_names = list(position_indices.keys())
        std_data = []
        
        for pos_name, indices in position_indices.items():
            if len(indices) > 0:
                pos_eulers = beta_results[beta_values[initial_idx]]['euler_angles'][indices]
                pos_std = np.std(pos_eulers, axis=0)  # Std for each Euler angle
                std_data.append(pos_std)
        
        std_data = np.array(std_data)
        
        x_pos = np.arange(len(position_names))
        width = 0.25
        
        for i in range(3):
            axes[3].bar(x_pos + i*width, std_data[:, i], width, 
                       label=f'{euler_labels[i]} Std Dev', color=colors[i], alpha=0.7)
        
        axes[3].set_title(f'Position Stability Comparison (Beta={initial_beta:.2f})')
        axes[3].set_xlabel('Calibration Position')
        axes[3].set_ylabel('Standard Deviation (degrees)')
        axes[3].set_xticks(x_pos + width)
        axes[3].set_xticklabels([name.title() for name in position_names], rotation=0)
        axes[3].legend()
        axes[3].grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        # Add controls - make more room for button
        plt.subplots_adjust(bottom=0.3)
        ax_beta_slider = plt.axes([0.1, 0.17, 0.8, 0.03])
        ax_alpha_slider = plt.axes([0.1, 0.12, 0.8, 0.03])
        ax_method_dropdown = plt.axes([0.1, 0.06, 0.2, 0.04])
        ax_apply_button = plt.axes([0.4, 0.01, 0.2, 0.04])
        
        # Beta slider
        beta_slider = Slider(ax_beta_slider, 'Beta', 0.01, 0.91, valinit=initial_beta, valstep=0.01)
        
        # Alpha slider for smoothing
        initial_alpha = 0.1
        alpha_slider = Slider(ax_alpha_slider, 'Alpha (Smoothing)', 0.01, 1.0, valinit=initial_alpha, valstep=0.01)
        
        # Smoothing method dropdown
        smoothing_methods = ['ema', 'kalman', 'savgol', 'gaussian', 'median']
        method_radio = RadioButtons(ax_method_dropdown, smoothing_methods, active=0)
        
        # Apply settings button
        apply_button = Button(ax_apply_button, 'Apply Settings')
        
        def apply_settings(event):
            """Apply current slider values and method selection to class variables"""
            self.madgBeta = beta_slider.val
            self.quatAlpha = alpha_slider.val  
            self.quatSmoothingMethod = method_radio.value_selected
            
            print(f"\n=== SETTINGS APPLIED ===")
            print(f"Beta: {self.madgBeta:.3f}")
            print(f"Alpha: {self.quatAlpha:.3f}")
            print(f"Smoothing Method: {self.quatSmoothingMethod}")
            print("Settings have been saved to Hand class variables")
            
            # Update button color to indicate settings were applied
            ax_apply_button.set_facecolor('lightgreen')
            fig.canvas.draw()
            
            # Close the plot after a short delay to show the green button
            import threading
            def close_plot():
                import time
                time.sleep(0.5)  # Brief delay to show the green button
                plt.close(fig)

            threading.Thread(target=close_plot, daemon=True).start()
            self._runCalibrations(flatSamples, flatTimes, rightSamples, rightTimes, leftSamples, leftTimes, upsideDownSamples, upsideDownTimes)
        
        apply_button.on_clicked(apply_settings)

        def apply_custom_smoothing(euler_data, alpha, method='ema'):
            """Apply different smoothing methods to Euler angle data"""
            smoothed_data = np.zeros_like(euler_data)
            
            if method == 'ema':
                smoothed_data[0] = euler_data[0]
                for t in range(1, len(euler_data)):
                    smoothed_data[t] = alpha * euler_data[t] + (1 - alpha) * smoothed_data[t-1]
                    
            elif method == 'kalman':
                Q = (1 - alpha) * 0.1
                R = alpha * 0.1
                x_est = euler_data[0]
                P_est = 1.0
                smoothed_data[0] = x_est
                
                for t in range(1, len(euler_data)):
                    x_pred = x_est
                    P_pred = P_est + Q
                    K = P_pred / (P_pred + R)
                    x_est = x_pred + K * (euler_data[t] - x_pred)
                    P_est = (1 - K) * P_pred
                    smoothed_data[t] = x_est
                    
            elif method == 'savgol':
                from scipy.signal import savgol_filter
                window_length = max(5, int(len(euler_data) * alpha * 0.1))
                if window_length % 2 == 0:
                    window_length += 1
                window_length = min(window_length, len(euler_data))
                if window_length >= 3:
                    smoothed_data = savgol_filter(euler_data, window_length, polyorder=2)
                else:
                    smoothed_data = euler_data.copy()
                    
            elif method == 'gaussian':
                from scipy.ndimage import gaussian_filter1d
                sigma = (1 - alpha) * 3
                smoothed_data = gaussian_filter1d(euler_data, sigma=sigma)
                
            elif method == 'median':
                from scipy.signal import medfilt
                kernel_size = max(3, int((1 - alpha) * 9))
                if kernel_size % 2 == 0:
                    kernel_size += 1
                median_filtered = medfilt(euler_data, kernel_size=kernel_size)
                
                smoothed_data[0] = median_filtered[0]
                for t in range(1, len(median_filtered)):
                    smoothed_data[t] = alpha * median_filtered[t] + (1 - alpha) * smoothed_data[t-1]
            
            return smoothed_data
        
        def update_plot(val=None):
            beta = beta_slider.val
            alpha = alpha_slider.val
            method = method_radio.value_selected
            beta_idx = np.argmin(np.abs(beta_values - beta))
            selected_beta = beta_values[beta_idx]
            
            # Clear all plots
            for ax in axes:
                ax.clear()
            
            # Get unsmoothed data and apply custom smoothing
            unsmoothed_data = beta_results[selected_beta]['euler_angles_unsmoothed']
            
            # Apply smoothing
            smoothed_data = np.zeros_like(unsmoothed_data)
            try:
                for i in range(3):
                    smoothed_data[:, i] = apply_custom_smoothing(unsmoothed_data[:, i], alpha, method)
            except Exception as e:
                print(f"Smoothing error with method {method}: {e}")
                for i in range(3):
                    smoothed_data[:, i] = apply_custom_smoothing(unsmoothed_data[:, i], alpha, 'ema')
                method = 'ema (fallback)'
            
            # Replot Euler angles for each position
            for pos_name, indices in position_indices.items():
                if len(indices) > 0:
                    pos_times = beta_results[selected_beta]['times'][indices]
                    pos_eulers = smoothed_data[indices]
                    
                    for i in range(3):
                        axes[i].plot(pos_times, pos_eulers[:, i], 
                                   color=position_colors[pos_name], linewidth=2, 
                                   label=f'{pos_name.title()}', alpha=0.8)
                        axes[i].set_title(f'{euler_labels[i]} (Beta={selected_beta:.2f}, Alpha={alpha:.2f}, {method})')
                        axes[i].set_xlabel('Time (s)')
                        axes[i].set_ylabel('Angle (degrees)')
                        axes[i].grid(True, alpha=0.3)
                        axes[i].legend()
            
            # Update stability comparison
            std_data = []
            for pos_name, indices in position_indices.items():
                if len(indices) > 0:
                    pos_eulers = smoothed_data[indices]
                    pos_std = np.std(pos_eulers, axis=0)
                    std_data.append(pos_std)
            
            std_data = np.array(std_data)
            x_pos = np.arange(len(position_names))
            width = 0.25
            
            for i in range(3):
                axes[3].bar(x_pos + i*width, std_data[:, i], width, 
                           label=f'{euler_labels[i]}', color=colors[i], alpha=0.7)
            
            axes[3].set_title(f'Stability Comparison (Beta={selected_beta:.2f}, {method})')
            axes[3].set_xlabel('Calibration Position')
            axes[3].set_ylabel('Standard Deviation (degrees)')
            axes[3].set_xticks(x_pos + width)
            axes[3].set_xticklabels([name.title() for name in position_names], rotation=0)
            axes[3].legend()
            axes[3].grid(True, alpha=0.3)
            
            fig.canvas.draw()
        
        beta_slider.on_changed(update_plot)
        alpha_slider.on_changed(update_plot)
        method_radio.on_clicked(update_plot)

        plt.suptitle('Interactive Beta Tuning',
                     fontsize=16, y=0.1)
        
        plt.show()

    def plotLatestSimulationData(self):
        """
        Plot comparisons of smoothed vs unsmoothed sensor data and Euler angles.
        Shows:
        1. Smoothed vs unsmoothed sensor data (3 accel, 3 gyro, 3 mag)
        2. Smoothed vs unsmoothed Euler angles
        3. Smoothed accelerometer data with smoothed Euler angles
        """
        if not self.smoothedFrameList or not self.unsmoothedFrameList:
            print("No recorded data available. Run some processing first to collect data.")
            return
            
        if not self.smoothedEulersList or not self.unsmoothedEulersList:
            print("No Euler angle data available. Run some processing first to collect data.")
            return
        
        # Convert lists to numpy arrays for easier manipulation
        smoothed_frames = np.array(self.smoothedFrameList)
        unsmoothed_frames = np.array(self.unsmoothedFrameList)
        smoothed_eulers_raw = np.array(self.smoothedEulersList)
        unsmoothed_eulers_raw = np.array(self.unsmoothedEulersList)
        
        # Extract palm Euler angles (index 0) if data is 3D, otherwise use as-is
        if len(smoothed_eulers_raw.shape) == 3:
            # Extract palm Euler angles (first set: index 0 of the 6 sets)
            smoothed_eulers = smoothed_eulers_raw[:, 0, :]  # Shape: (n, 3)
            unsmoothed_eulers = unsmoothed_eulers_raw[:, 0, :]  # Shape: (n, 3)
        else:
            # Data is already 2D (n, 3)
            smoothed_eulers = smoothed_eulers_raw
            unsmoothed_eulers = unsmoothed_eulers_raw
        
        # Create time axis (assuming consistent sampling)
        time_frames = np.arange(len(smoothed_frames)) / self.sample_rate
        time_eulers = np.arange(len(smoothed_eulers)) / self.sample_rate
        
        # Create figure with subplots
        fig = plt.figure(figsize=(20, 16))
        fig.suptitle('Smoothed vs Unsmoothed Data Comparison', fontsize=16, fontweight='bold')
        
        # Define sensor labels
        sensor_labels = ['Accel X', 'Accel Y', 'Accel Z', 'Gyro X', 'Gyro Y', 'Gyro Z', 'Mag X', 'Mag Y', 'Mag Z']
        euler_labels = ['Roll (Y)', 'Pitch (Z)', 'Yaw (X)']
        colors = ['red', 'green', 'blue', 'orange', 'purple', 'brown', 'pink', 'gray', 'cyan']
        
        # ===== SECTION 1: SMOOTHED VS UNSMOOTHED SENSOR DATA =====
        for i in range(9):
            ax = plt.subplot(4, 3, i + 1)
            
            # Plot unsmoothed data (thinner, more transparent)
            ax.plot(time_frames, unsmoothed_frames[:, i], color=colors[i], alpha=0.5, 
                   linewidth=1, linestyle=':', label='Unsmoothed')
            
            # Plot smoothed data (thicker, more opaque)
            ax.plot(time_frames, smoothed_frames[:, i], color=colors[i], alpha=0.9, 
                   linewidth=2, label='Smoothed')
            
            ax.set_title(f'{sensor_labels[i]}')
            ax.set_xlabel('Time (s)')
            ax.set_ylabel('Value')
            ax.legend()
            ax.grid(True, alpha=0.3)
            
            # Add statistics
            smooth_std = np.std(smoothed_frames[:, i])
            unsmooth_std = np.std(unsmoothed_frames[:, i])
            reduction = ((unsmooth_std - smooth_std) / unsmooth_std) * 100 if unsmooth_std > 0 else 0
            
            stats_text = f'Noise↓: {reduction:.1f}%'
            ax.text(0.02, 0.98, stats_text, transform=ax.transAxes, 
                   verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8),
                   fontsize=9)
        
        # ===== SECTION 2: SMOOTHED VS UNSMOOTHED EULER ANGLES =====
        euler_colors = ['red', 'green', 'blue']
        
        for i in range(3):
            ax = plt.subplot(4, 3, i + 10)  # Row 4, positions 10, 11, 12
            
            # Plot unsmoothed Euler angles (thinner, more transparent)
            ax.plot(time_eulers, np.degrees(unsmoothed_eulers[:, i]), color=euler_colors[i], 
                   alpha=0.5, linewidth=1, linestyle=':', label='Unsmoothed')
            
            # Plot smoothed Euler angles (thicker, more opaque)
            ax.plot(time_eulers, np.degrees(smoothed_eulers[:, i]), color=euler_colors[i], 
                   alpha=0.9, linewidth=2, label='Smoothed')
            
            ax.set_title(f'{euler_labels[i]} Angles')
            ax.set_xlabel('Time (s)')
            ax.set_ylabel('Angle (degrees)')
            ax.legend()
            ax.grid(True, alpha=0.3)
            
            # Add statistics
            smooth_std = np.std(np.degrees(smoothed_eulers[:, i]))
            unsmooth_std = np.std(np.degrees(unsmoothed_eulers[:, i]))
            reduction = ((unsmooth_std - smooth_std) / unsmooth_std) * 100 if unsmooth_std > 0 else 0
            
            stats_text = f'Noise↓: {reduction:.1f}%'
            ax.text(0.02, 0.98, stats_text, transform=ax.transAxes, 
                   verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.8),
                   fontsize=9)
        
        plt.tight_layout()
        plt.subplots_adjust(top=0.94)  # Make room for suptitle
        
        # ===== SECTION 3: NEW FIGURE - SMOOTHED ACCELEROMETER WITH SMOOTHED EULER ANGLES =====
        fig2 = plt.figure(figsize=(16, 10))
        fig2.suptitle('Smoothed Accelerometer Data vs Smoothed Euler Angles', fontsize=16, fontweight='bold')
        
        # Create subplots: 3x2 grid
        # Top row: Individual accelerometer axes with corresponding Euler angles
        # Bottom row: Combined plots
        
        accel_labels = ['Accel X', 'Accel Y', 'Accel Z']
        accel_colors = ['red', 'green', 'blue']
        
        # Plot each accelerometer axis with its corresponding Euler angle
        for i in range(3):
            # Accelerometer data subplot
            ax1 = plt.subplot(3, 2, i*2 + 1)
            ax1.plot(time_frames, smoothed_frames[:, i], color=accel_colors[i], 
                    linewidth=2, label=f'Smoothed {accel_labels[i]}')
            ax1.set_title(f'Smoothed {accel_labels[i]}')
            ax1.set_xlabel('Time (s)')
            ax1.set_ylabel('Acceleration')
            ax1.legend()
            ax1.grid(True, alpha=0.3)
            
            # Corresponding Euler angle subplot  
            ax2 = plt.subplot(3, 2, i*2 + 2)
            ax2.plot(time_eulers, np.degrees(smoothed_eulers[:, i]), color=euler_colors[i], 
                    linewidth=2, label=f'Smoothed {euler_labels[i]}')
            ax2.set_title(f'Smoothed {euler_labels[i]}')
            ax2.set_xlabel('Time (s)')
            ax2.set_ylabel('Angle (degrees)')
            ax2.legend()
            ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.subplots_adjust(top=0.94)
        
        # ===== SECTION 4: NEW FIGURE - COMBINED CORRELATION ANALYSIS =====
        fig3 = plt.figure(figsize=(18, 12))
        fig3.suptitle('Correlation Analysis: Smoothed Accelerometer vs Euler Angles', fontsize=16, fontweight='bold')
        
        # Combined time series plot
        ax1 = plt.subplot(2, 2, 1)
        
        # Normalize data for comparison (scale to similar ranges)
        def normalize_data(data):
            return (data - np.mean(data)) / (np.std(data) + 1e-8)
        
        # Plot normalized accelerometer and Euler data together
        for i in range(3):
            norm_accel = normalize_data(smoothed_frames[:, i])
            norm_euler = normalize_data(np.degrees(smoothed_eulers[:, i]))
            
            ax1.plot(time_frames, norm_accel, color=accel_colors[i], 
                    linewidth=2, alpha=0.7, label=f'Accel {accel_labels[i][-1]}')
            ax1.plot(time_eulers, norm_euler, color=euler_colors[i], 
                    linewidth=2, linestyle='--', alpha=0.7, label=f'Euler {euler_labels[i][:4]}')
        
        ax1.set_title('Normalized Smoothed Data Comparison')
        ax1.set_xlabel('Time (s)')
        ax1.set_ylabel('Normalized Value')
        ax1.legend(bbox_to_anchor=(1.05, 1), loc='upper left')
        ax1.grid(True, alpha=0.3)
        
        # Correlation matrix
        ax2 = plt.subplot(2, 2, 2)
        
        # Compute correlation between accelerometer and Euler data
        # Match time indices (use shorter array length)
        min_len = min(len(smoothed_frames), len(smoothed_eulers))
        accel_data = smoothed_frames[:min_len, :3]  # Only first 3 (accelerometer)
        euler_data = np.degrees(smoothed_eulers[:min_len, :])
        
        # Combine data for correlation matrix
        combined_data = np.hstack([accel_data, euler_data])
        corr_matrix = np.corrcoef(combined_data.T)
        
        # Plot correlation matrix
        im = ax2.imshow(corr_matrix, cmap='RdBu', vmin=-1, vmax=1)
        ax2.set_title('Correlation Matrix')
        
        # Add labels
        all_labels = ['Acc X', 'Acc Y', 'Acc Z', 'Roll', 'Pitch', 'Yaw']
        ax2.set_xticks(range(len(all_labels)))
        ax2.set_yticks(range(len(all_labels)))
        ax2.set_xticklabels(all_labels, rotation=0)
        ax2.set_yticklabels(all_labels)
        
        # Add correlation values as text
        for i in range(len(all_labels)):
            for j in range(len(all_labels)):
                ax2.text(j, i, f'{corr_matrix[i, j]:.2f}', 
                        ha='center', va='center', fontsize=8)
        
        plt.colorbar(im, ax=ax2)
        
        # Scatter plots for strongest correlations
        ax3 = plt.subplot(2, 2, 3)
        # Find strongest correlation between accel and euler (excluding self-correlations)
        accel_euler_corr = corr_matrix[:3, 3:]
        max_corr_idx = np.unravel_index(np.argmax(np.abs(accel_euler_corr)), accel_euler_corr.shape)
        
        accel_idx, euler_idx = max_corr_idx
        strongest_corr = accel_euler_corr[accel_idx, euler_idx]
        
        ax3.scatter(accel_data[:, accel_idx], euler_data[:, euler_idx], 
                   alpha=0.6, c=time_frames[:min_len], cmap='viridis')
        ax3.set_xlabel(f'Smoothed {accel_labels[accel_idx]}')
        ax3.set_ylabel(f'Smoothed {euler_labels[euler_idx]}')
        ax3.set_title(f'Strongest Correlation: {strongest_corr:.3f}')
        ax3.grid(True, alpha=0.3)
        
        # Statistics summary
        ax4 = plt.subplot(2, 2, 4)
        ax4.axis('off')
        
        # Calculate comprehensive statistics
        stats_text = "=== SMOOTHING STATISTICS ===\n\n"
        
        # Sensor data noise reduction
        stats_text += "Sensor Noise Reduction:\n"
        for i in range(9):
            smooth_std = np.std(smoothed_frames[:, i])
            unsmooth_std = np.std(unsmoothed_frames[:, i])
            reduction = ((unsmooth_std - smooth_std) / unsmooth_std) * 100 if unsmooth_std > 0 else 0
            stats_text += f"  {sensor_labels[i]}: {reduction:.1f}%\n"
        
        stats_text += "\nEuler Angle Noise Reduction:\n"
        for i in range(3):
            smooth_std = np.std(np.degrees(smoothed_eulers[:, i]))
            unsmooth_std = np.std(np.degrees(unsmoothed_eulers[:, i]))
            reduction = ((unsmooth_std - smooth_std) / unsmooth_std) * 100 if unsmooth_std > 0 else 0
            stats_text += f"  {euler_labels[i]}: {reduction:.1f}%\n"
        
        stats_text += f"\nSmoothing Method: {self.rawSmoothingMethod}\n"
        stats_text += f"Alpha Parameters:\n"
        stats_text += f"  Accel: {self.accelAlpha}\n"
        stats_text += f"  Gyro: {self.gyroAlpha}\n"
        stats_text += f"  Mag: {self.magAlpha}\n"
        stats_text += f"  Euler: {self.quatAlpha}\n"
        
        stats_text += f"\nData Points:\n"
        stats_text += f"  Sensor frames: {len(smoothed_frames)}\n"
        stats_text += f"  Euler samples: {len(smoothed_eulers)}\n"
        stats_text += f"  Sample rate: {self.sample_rate:.1f} Hz\n"
        
        ax4.text(0.05, 0.95, stats_text, transform=ax4.transAxes, fontsize=10,
                verticalalignment='top', fontfamily='monospace',
                bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8))
        
        plt.tight_layout()
        plt.subplots_adjust(top=0.94)
        
        # Show all plots
        plt.show()
        
        print(f"=== SMOOTHING ANALYSIS COMPLETE ===")
        print(f"Processed {len(smoothed_frames)} sensor frames and {len(smoothed_eulers)} Euler angle samples")
        print(f"Smoothing method: {self.rawSmoothingMethod}")
        print(f"Plots generated successfully!")

    def saveSmoothedDataToCSV(self, filename=None):
        """
        Save smoothed and unsmoothed sensor data and Euler angles to a CSV file.
        
        Args:
            filename (str, optional): Custom filename. If None, generates timestamp-based name.
            
        Returns:
            str: The filename that was used to save the data
        """
        if not self.smoothedFrameList or not self.unsmoothedFrameList:
            print("Error: No sensor frame data available to save.")
            return None
            
        if not self.smoothedEulersList or not self.unsmoothedEulersList:
            print("Error: No Euler angle data available to save.")
            return None
        
        # Generate filename if not provided
        if filename is None:
            timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"smoothed_data_comparison_{timestamp}.csv"
        
        # Ensure .csv extension
        if not filename.endswith('.csv'):
            filename += '.csv'
        
        # Convert lists to numpy arrays
        smoothed_frames = np.array(self.smoothedFrameList)
        unsmoothed_frames = np.array(self.unsmoothedFrameList)
        smoothed_eulers = np.array(self.smoothedEulersList)
        unsmoothed_eulers = np.array(self.unsmoothedEulersList)
        
        # Create time axes
        time_frames = np.arange(len(smoothed_frames)) / self.sample_rate
        time_eulers = np.arange(len(smoothed_eulers)) / self.sample_rate
        
        # Determine the maximum length to handle potential size differences
        max_len = max(len(smoothed_frames), len(smoothed_eulers))
        
        # Prepare data arrays with padding if necessary
        def pad_array(arr, target_len):
            if len(arr) < target_len:
                # Pad with NaN values, handling 2D arrays (most common case)
                if len(arr.shape) == 2:
                    padded = np.full((target_len, arr.shape[1]), np.nan)
                    padded[:len(arr)] = arr
                else:
                    # 1D array
                    padded = np.full(target_len, np.nan)
                    padded[:len(arr)] = arr
                return padded
            else:
                return arr[:target_len]
        
        def pad_time_array(time_arr, target_len, sample_rate):
            if len(time_arr) < target_len:
                # Extend time array linearly
                last_time = time_arr[-1] if len(time_arr) > 0 else 0
                additional_times = np.arange(1, target_len - len(time_arr) + 1) / sample_rate + last_time
                return np.concatenate([time_arr, additional_times])
            else:
                return time_arr[:target_len]
        
        # Pad arrays to same length
        smoothed_frames_padded = pad_array(smoothed_frames, max_len)
        unsmoothed_frames_padded = pad_array(unsmoothed_frames, max_len)
        smoothed_eulers_padded = pad_array(smoothed_eulers, max_len)
        unsmoothed_eulers_padded = pad_array(unsmoothed_eulers, max_len)
        time_frames_padded = pad_time_array(time_frames, max_len, self.sample_rate)
        time_eulers_padded = pad_time_array(time_eulers, max_len, self.sample_rate)
        
        try:
            import csv as csv_module
            
            with open(filename, 'w', newline='') as csvfile:
                writer = csv_module.writer(csvfile)
                
                # Write header with metadata
                writer.writerow(['# Smoothed vs Unsmoothed Data Comparison'])
                writer.writerow([f'# Generated: {datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")}'])
                writer.writerow([f'# Sample Rate: {self.sample_rate} Hz'])
                writer.writerow([f'# Raw Smoothing Method: {self.rawSmoothingMethod}'])
                writer.writerow([f'# Euler Smoothing Method: {self.quatSmoothingMethod}'])
                writer.writerow([f'# Alpha Accel: {self.accelAlpha}'])
                writer.writerow([f'# Alpha Gyro: {self.gyroAlpha}'])
                writer.writerow([f'# Alpha Mag: {self.magAlpha}'])
                writer.writerow([f'# Alpha Euler: {self.quatAlpha}'])
                writer.writerow([f'# Data Points: {max_len}'])
                writer.writerow([''])  # Empty row separator
                
                # Write column headers
                headers = [
                    'Time_Frames', 'Time_Eulers',
                    # Smoothed sensor data (9 columns)
                    'Smooth_Accel_X', 'Smooth_Accel_Y', 'Smooth_Accel_Z',
                    'Smooth_Gyro_X', 'Smooth_Gyro_Y', 'Smooth_Gyro_Z',
                    'Smooth_Mag_X', 'Smooth_Mag_Y', 'Smooth_Mag_Z',
                    # Unsmoothed sensor data (9 columns)  
                    'Unsmooth_Accel_X', 'Unsmooth_Accel_Y', 'Unsmooth_Accel_Z',
                    'Unsmooth_Gyro_X', 'Unsmooth_Gyro_Y', 'Unsmooth_Gyro_Z',
                    'Unsmooth_Mag_X', 'Unsmooth_Mag_Y', 'Unsmooth_Mag_Z',
                    # Smoothed Euler angles (3 columns, in radians)
                    'Smooth_Euler_Roll', 'Smooth_Euler_Pitch', 'Smooth_Euler_Yaw',
                    # Unsmoothed Euler angles (3 columns, in radians)
                    'Unsmooth_Euler_Roll', 'Unsmooth_Euler_Pitch', 'Unsmooth_Euler_Yaw',
                    # Smoothed Euler angles in degrees (for convenience)
                    'Smooth_Euler_Roll_Deg', 'Smooth_Euler_Pitch_Deg', 'Smooth_Euler_Yaw_Deg',
                    # Unsmoothed Euler angles in degrees (for convenience)
                    'Unsmooth_Euler_Roll_Deg', 'Unsmooth_Euler_Pitch_Deg', 'Unsmooth_Euler_Yaw_Deg'
                ]
                writer.writerow(headers)
                
                # Write data rows
                for i in range(max_len):
                    row = [
                        time_frames_padded[i], time_eulers_padded[i],
                        # Smoothed sensor data
                        *smoothed_frames_padded[i],
                        # Unsmoothed sensor data
                        *unsmoothed_frames_padded[i],
                        # Smoothed Euler angles (radians)
                        *smoothed_eulers_padded[i],
                        # Unsmoothed Euler angles (radians)
                        *unsmoothed_eulers_padded[i],
                        # Smoothed Euler angles (degrees)
                        *np.degrees(smoothed_eulers_padded[i]),
                        # Unsmoothed Euler angles (degrees)
                        *np.degrees(unsmoothed_eulers_padded[i])
                    ]
                    writer.writerow(row)
            
            print(f"✓ Smoothed data saved successfully to: {filename}")
            print(f"  - Data points: {max_len}")
            print(f"  - Sensor frames: {len(self.smoothedFrameList)}")
            print(f"  - Euler samples: {len(self.smoothedEulersList)}")
            print(f"  - Columns: {len(headers)}")
            
            return filename
            
        except Exception as e:
            print(f"Error saving data to CSV: {e}")
            return None

    def loadAndPlotSmoothedDataFromCSV(self, filename):
        """
        Load smoothed and unsmoothed data from CSV file and generate comparison plots.
        
        Args:
            filename (str): Path to the CSV file containing smoothed data
            
        Returns:
            bool: True if successful, False otherwise
        """
        if not os.path.exists(filename):
            print(f"Error: File '{filename}' not found.")
            return False
        
        try:
            import csv as csv_module
            
            # Read metadata and data from CSV
            metadata = {}
            data_rows = []
            headers = None
            reading_data = False
            
            with open(filename, 'r') as csvfile:
                reader = csv_module.reader(csvfile)
                
                for row in reader:
                    if not row:  # Skip empty rows
                        continue
                        
                    if row[0].startswith('#'):
                        # Parse metadata
                        if ':' in row[0]:
                            key_value = row[0][1:].strip().split(':', 1)
                            if len(key_value) == 2:
                                key, value = key_value
                                metadata[key.strip()] = value.strip()
                    elif not reading_data and row[0] == 'Time_Frames':
                        # This is the header row
                        headers = row
                        reading_data = True
                    elif reading_data:
                        # This is a data row
                        data_rows.append([float(x) if x != '' and not (x.lower() == 'nan') else np.nan for x in row])
            
            if not data_rows or not headers:
                print("Error: No valid data found in CSV file.")
                return False
            
            # Convert to numpy array
            data_array = np.array(data_rows)
            print(f"Loaded data shape: {data_array.shape}")
            print(f"Metadata: {metadata}")
            
            # Extract data columns based on headers
            col_indices = {header: i for i, header in enumerate(headers)}
            
            # Extract time arrays
            time_frames = data_array[:, col_indices['Time_Frames']]
            time_eulers = data_array[:, col_indices['Time_Eulers']]
            
            # Extract sensor data (remove NaN rows)
            smoothed_sensor_cols = [
                'Smooth_Accel_X', 'Smooth_Accel_Y', 'Smooth_Accel_Z',
                'Smooth_Gyro_X', 'Smooth_Gyro_Y', 'Smooth_Gyro_Z',
                'Smooth_Mag_X', 'Smooth_Mag_Y', 'Smooth_Mag_Z'
            ]
            
            unsmoothed_sensor_cols = [
                'Unsmooth_Accel_X', 'Unsmooth_Accel_Y', 'Unsmooth_Accel_Z',
                'Unsmooth_Gyro_X', 'Unsmooth_Gyro_Y', 'Unsmooth_Gyro_Z',
                'Unsmooth_Mag_X', 'Unsmooth_Mag_Y', 'Unsmooth_Mag_Z'
            ]
            
            # Extract Euler data (in radians)
            smoothed_euler_cols = ['Smooth_Euler_Roll', 'Smooth_Euler_Pitch', 'Smooth_Euler_Yaw']
            unsmoothed_euler_cols = ['Unsmooth_Euler_Roll', 'Unsmooth_Euler_Pitch', 'Unsmooth_Euler_Yaw']
            
            # Get data arrays
            smoothed_sensors = data_array[:, [col_indices[col] for col in smoothed_sensor_cols]]
            unsmoothed_sensors = data_array[:, [col_indices[col] for col in unsmoothed_sensor_cols]]
            smoothed_eulers = data_array[:, [col_indices[col] for col in smoothed_euler_cols]]
            unsmoothed_eulers = data_array[:, [col_indices[col] for col in unsmoothed_euler_cols]]
            
            # Remove rows with all NaN values
            valid_sensor_rows = ~np.isnan(smoothed_sensors).all(axis=1)
            valid_euler_rows = ~np.isnan(smoothed_eulers).all(axis=1)
            
            # Filter data to valid rows
            time_frames_clean = time_frames[valid_sensor_rows]
            time_eulers_clean = time_eulers[valid_euler_rows]
            smoothed_sensors_clean = smoothed_sensors[valid_sensor_rows]
            unsmoothed_sensors_clean = unsmoothed_sensors[valid_sensor_rows]
            smoothed_eulers_clean = smoothed_eulers[valid_euler_rows]
            unsmoothed_eulers_clean = unsmoothed_eulers[valid_euler_rows]
            
            print(f"Valid sensor frames: {len(smoothed_sensors_clean)}")
            print(f"Valid Euler samples: {len(smoothed_eulers_clean)}")
            
            # Temporarily update instance variables for plotting
            original_sample_rate = self.sample_rate
            original_raw_method = self.rawSmoothingMethod
            original_quat_method = self.quatSmoothingMethod
            original_smoothed_frames = self.smoothedFrameList.copy()
            original_unsmoothed_frames = self.unsmoothedFrameList.copy()
            original_smoothed_eulers = self.smoothedEulersList.copy()
            original_unsmoothed_eulers = self.unsmoothedEulersList.copy()
            
            # Update instance variables with loaded data
            if 'Sample Rate' in metadata:
                self.sample_rate = float(metadata['Sample Rate'].replace(' Hz', ''))
            if 'Raw Smoothing Method' in metadata:
                self.rawSmoothingMethod = metadata['Raw Smoothing Method']
            if 'Euler Smoothing Method' in metadata:
                self.quatSmoothingMethod = metadata['Euler Smoothing Method']
            
            # Convert arrays to lists for the plotting function
            self.smoothedFrameList = [row for row in smoothed_sensors_clean]
            self.unsmoothedFrameList = [row for row in unsmoothed_sensors_clean]
            self.smoothedEulersList = [row for row in smoothed_eulers_clean]
            self.unsmoothedEulersList = [row for row in unsmoothed_eulers_clean]
            
            print(f"Generating plots for data from: {filename}")
            
            # Call the plotting function
            self.plotLatestSimulationData()
            
            # Restore original instance variables
            self.sample_rate = original_sample_rate
            self.rawSmoothingMethod = original_raw_method
            self.quatSmoothingMethod = original_quat_method
            self.smoothedFrameList = original_smoothed_frames
            self.unsmoothedFrameList = original_unsmoothed_frames
            self.smoothedEulersList = original_smoothed_eulers
            self.unsmoothedEulersList = original_unsmoothed_eulers

            
            print(f"✓ Successfully loaded and plotted data from: {filename}")
            return True
            
        except Exception as e:
            print(f"Error loading and plotting CSV data: {e}")
            import traceback
            traceback.print_exc()
            return False

# endregion
