import serial

ser = serial.Serial('COM10', 115200, timeout=1)

while True:
    line = ser.readline().decode('utf-8').strip()
    if line:
        try:
            ax, ay, az, gx, gy, gz = map(float, line.split(","))
            print(f"Accel[g]: {ax:.3f}, {ay:.3f}, {az:.3f} | Gyro[dps]: {gx:.3f}, {gy:.3f}, {gz:.3f}")
        except ValueError:
            print("Bad line:", line)
