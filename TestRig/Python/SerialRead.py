import serial
import struct

ser = serial.Serial("/dev/tty.usbserial-0001", 115200)

while True:
    if ser.read(1) == b'\xAA':  # Wait for start byte
        data = ser.read(12)
        ax, ay, az, gx, gy, gz = struct.unpack('<hhhhhh', data)
        print(f"Accel: {ax}, {ay}, {az} | Gyro: {gx}, {gy}, {gz}")
