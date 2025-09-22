import numpy as np
import serial

def receiveData(ser):
    '''
    Parameters: 
    ------------
    ser  : serial object for reading data from serial port

    Returns:
    --------
    vals : nparray of 39 float values from sensor packet
    '''
    line = ser.readline().decode('utf-8').strip()

    s = line.strip().rstrip('*').strip()
    parts = [p.strip() for p in s.split(',') if p.strip() != ""]
    vals = [float(p) for p in parts]

    return np.array(vals)

def unwrapData(data):
    '''
    Parameters: 
    ------------
    vals    : nparray of 39 float values from sensor packet

    Returns:
    --------
    P       : nparray of 9 float values for palm [ax, ay, az, gx, gy, gz, mx, my, mz]
    fingers : nparray of shape (5,6) for 5 fingers, each with [ax, ay, az, gx, gy, gz]
    '''

    P  = np.array(data[0:9])     # → [ax, ay, az, gx, gy, gz, mx, my, mz]
    F1 = np.array(data[9:15])   # → [ax, ay, az, gx, gy, gz]
    F2 = np.array(data[15:21])  # → [ax, ay, az, gx, gy, gz]
    F3 = np.array(data[21:27])  # → [ax, ay, az, gx, gy, gz]
    F4 = np.array(data[27:33])  # → [ax, ay, az, gx, gy, gz]
    F5 = np.array(data[33:39])  # → [ax, ay, az, gx, gy, gz]

    return P, np.array([F1, F2, F3, F4, F5])



