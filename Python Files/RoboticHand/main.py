# PSEUDO CODE:
# -----------------------------------------------------------------------------------------------------------------------------------------
# -- START UP --
# * Initialize serial/bluetooth communication with robotic hand
# * Send command to calibrate sensors according to closed fist:
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |    
# * Take many samples and average to get calibration positions, store closed fist values as minimum position values
# * Send command to calibrate sensors according to closed fist:
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |    
# * Take many samples and average to get calibration positions, store closed fist values as minimum position values
# * Send command to start streaming sensor data
# * Initialize Madgwick filter for sensor fusion
# * Set up data structures to hold incoming sensor data and computed orientations
# 
# -- RUN CONTINUOUSLY --
# * Receive sensor data from robotic hand : 39 total values
#    ax,ay,az,gx,gy,gz,mx,my,mz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz,ax,ay,az,gx,gy,gz*
#   |--------------------------|-----------------|-----------------|-----------------|-----------------|-----------------|
#   |          PALM            |       F1        |       F2        |        F3       |       F4        |       F5        |           
# * Separate sensor data into individual finger data
# * Apply Madgwick filter to each finger's data to get orientation (quaternion)
# * Use palm as reference frame to calculate relative orientation of each finger
# * Convert quaternion to Euler angles (roll, pitch, yaw) for each finger
# -----------------------------------------------------------------------------------------------------------------------------------------

# ------ Import libraries ------ 
import numpy as np
import serial
import dataProc as dP
from hand import Hand
import dataVis as dV

# ----- Initialise parameters -----
port = 'COM10'          # Serial port for communication with robotic hand
baudrate = 115200        # Baud rate for serial communication
timeout = 1              # Read timeout in seconds
sample_rate = 100        # Sample rate in Hz
hand = Hand(sample_rate) # Create Hand object to manage hand state and processing

ser = serial.Serial(port, baudrate, timeout) # Open serial port

# ----- Calibration routines -----
splaySamples = [] # To hold splayed position values for each finger
fistSamples = []  # To hold closed fist position values for each finger

print("Calibrating splay position. Please place palm on flat surface and hold still.")
input("Press Enter to continue.")
splaySamples = np.array([dp.receiveData(ser) for _ in range(100)])
print("Splay position recorded.")

print("Calibrating fist position. Please make a fist and hold still.")
input("Press Enter to continue.")
fistSamples = np.array([dp.receiveData(ser) for _ in range(100)])
print("Fist position recorded.")

hand.calibrate(splaySamples, fistSamples) # Calibrate hand with splay and fist data

# ----- Main loop to continuously receive and process data -----
input("Press Enter to start streaming data. Press Ctrl+C to stop.")

try:
    while True:
        packet = dP.receiveData(ser) # Receive data packet from serial
        hand.updateHand(packet) # Update hand state with new data packet
        dV.animate_hand(hand.getQuats())

except KeyboardInterrupt:
    print("Stopping data stream.")

finally:
    ser.close()
    print("Serial port closed.")



