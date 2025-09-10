import serial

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