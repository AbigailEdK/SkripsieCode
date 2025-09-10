import ChattyHandFunctions as CHF
from vpython import *   
import serial

# Initialize
palm_filter = CHF.MadgwickFilterWrapper(beta=0.1, sample_period=1/100)
finger_filters = [CHF.MadgwickFilterWrapper(beta=0.1, sample_period=1/100) for _ in range(5)]
ser = serial.Serial('COM3', 115200)  # change port

# Calibrate
calibration = CHF.calibrate_hand(palm_filter, finger_filters, ser)

# Real-time simulation loop
hand = CHF.Hand3D()
scene.center = vector(0,0.05,0)
scene.autoscale = True

while True:
    rate(60)
    line = ser.readline().decode('utf-8')
    data = CHF.parse_serial_data(line)
    quats = CHF.update_all_filters(palm_filter, finger_filters, data)
    
    palm_corrected, fingers_corrected = CHF.apply_calibration(quats['palm'], quats['fingers'], calibration)
    finger_joints = CHF.all_fingers_to_joint_angles(fingers_corrected)
    
    hand.update(finger_joints, palm_corrected)
