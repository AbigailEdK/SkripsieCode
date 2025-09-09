import serial
import pandas as pd
import os

# def stream_serial(port='COM10', baudrate=115200, timeout=1):
#     """
#     Continuously read IMU data (ax, ay, az, gx, gy, gz) from a serial port.

#     Args:
#         port (str): Serial port name (e.g., 'COM10' or '/dev/ttyUSB0').
#         baudrate (int): Baud rate for communication.
#         timeout (float): Timeout in seconds for reading.

#     Yields:
#         tuple: (ax, ay, az, gx, gy, gz) as floats
#     """
#     ser = serial.Serial(port, baudrate, timeout=timeout)
#     try:
#         while True:
#             line = ser.readline().decode('utf-8').strip()
#             if line:
#                 try:
#                     ax, ay, az, gx, gy, gz = map(float, line.split(","))
#                     yield ax, ay, az, gx, gy, gz
#                 except ValueError:
#                     # Skip corrupted / incomplete lines
#                     continue
#     except KeyboardInterrupt:
#         print("\nStopping serial stream...")
#     finally:
#         ser.close()
#         print("Serial port closed.")

def stream_serial(port='COM10', baudrate=115200, timeout=1):
    """
    Stream each sensor packet individually.
    Yields tuples depending on whether Palm or Finger packet.
    """
    ser = serial.Serial(port, baudrate, timeout=timeout)
    try:
        while True:
            line = ser.readline().decode('utf-8').strip()
            if line:
                try:
                    values = list(map(float, line.split(",")))
                    yield values
                except ValueError:
                    continue
    except KeyboardInterrupt:
        print("\nStopping serial stream...")
    finally:
        ser.close()


def stream_frames(port='COM10', baudrate=115200, timeout=1):
    """
    Stream full hand frames: Palm + F1..F5 in one dictionary.
    Returns one frame at a time.
    """
    ser = serial.Serial(port, baudrate, timeout=timeout)
    try:
        while True:
            frame = {}
            # Palm (9 values: ax, ay, az, gx, gy, gz, mx, my, mz)
            line = ser.readline().decode('utf-8').strip()
            if not line:
                continue
            try:
                palm_vals = list(map(float, line.split(",")))
                if len(palm_vals) == 9:
                    frame["Palm"] = palm_vals
                else:
                    continue
            except ValueError:
                continue

            # Fingers (6 values each: ax, ay, az, gx, gy, gz)
            fingers = ["F1", "F2", "F3", "F4", "F5"]
            for f in fingers:
                line = ser.readline().decode('utf-8').strip()
                if not line:
                    break
                try:
                    vals = list(map(float, line.split(",")))
                    if len(vals) == 6:
                        frame[f] = vals
                    else:
                        break
                except ValueError:
                    break

            # Only yield if we got a full frame
            if len(frame) == 6:
                yield frame
    except KeyboardInterrupt:
        print("\nStopping serial frame stream...")
    finally:
        ser.close()

def stream_csv(filename="fake_hand_wave.csv"):
    """
    Stream hand data frame-by-frame from a CSV file located in the same
    directory as this script.
    Each row = Palm (9 values) + F1..F5 (6 values each).
    Yields a dictionary like stream_frames().
    """
    # Build full path relative to script location
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, filename)

    df = pd.read_csv(csv_path)

    # Expected order of columns
    palm_cols = ["Palm_ax", "Palm_ay", "Palm_az",
                 "Palm_gx", "Palm_gy", "Palm_gz",
                 "Palm_mx", "Palm_my", "Palm_mz"]
    finger_cols = {
        f"F{i}": [f"F{i}_ax", f"F{i}_ay", f"F{i}_az",
                  f"F{i}_gx", f"F{i}_gy", f"F{i}_gz"]
        for i in range(1, 6)
    }

    for _, row in df.iterrows():
        frame = {"Palm": [row[c] for c in palm_cols]}
        for f, cols in finger_cols.items():
            frame[f] = [row[c] for c in cols]
        yield frame