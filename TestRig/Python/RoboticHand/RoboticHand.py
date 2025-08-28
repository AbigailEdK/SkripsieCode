from SerialFunctions import stream_serial

for ax, ay, az, gx, gy, gz in stream_serial():
    print(f"Accel[g]: {ax:.3f}, {ay:.3f}, {az:.3f} | Gyro[dps]: {gx:.3f}, {gy:.3f}, {gz:.3f}")
